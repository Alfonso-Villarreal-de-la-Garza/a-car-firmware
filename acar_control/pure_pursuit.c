#include "pure_pursuit.h"
#include "xbox_motion_policy.h"
#include <math.h>
#include <stddef.h>

/* Geometry follows Coulter, CMU-RI-TR-92-01 (1992), expressed with +X
 * forward/+Y left. The first forward circle intersection is selected in path
 * order; nearest-point searches never jump to another branch of a crossing. */
static const float pi=3.14159265358979323846f;
static bool Range(float x,float lower,float upper)
{ return isfinite(x)&&x>=lower&&x<=upper; }
static float Clamp(float x,float lower,float upper)
{ return x<lower?lower:x>upper?upper:x; }
static void Zero(PurePursuit *p)
{
  p->command_speed_mps=p->command_turn_rad_s=0;
  for(unsigned w=0;w<4;w++)p->target_rpm[w]=0;
}
static bool Fail(PurePursuit *p,PurePursuitReason reason)
{
  if(p){Zero(p);p->state=PURE_PURSUIT_FAULT;p->reason=reason;}
  return false;
}
static bool Pose(const PurePursuitConfig *c,float x,float y,float yaw)
{
  const float limit=c->coordinate_limit_m+.5f;
  return Range(x,-limit,limit)&&Range(y,-limit,limit)&&Range(yaw,-pi,pi);
}
PurePursuitConfig PurePursuitConfig_Default(void)
{
  return (PurePursuitConfig){.cruise_speed_mps=.08f,.lookahead_m=.20f,
    .track_m=.20f,.wheel_diameter_m=.068f,.max_wheel_rpm=45,.max_turn_rad_s=.6f,
    .linear_accel_mps2=.25f,.angular_accel_rad_s2=1.2f,.goal_tolerance_m=.03f,
    .max_cross_track_m=.15f,.start_tolerance_m=.15f,.max_start_heading_rad=pi/3,
    .coordinate_limit_m=3,.path_length_limit_m=5,.limit_policy=PURE_PURSUIT_POLICY_LEGACY};
}
bool PurePursuitConfig_Valid(const PurePursuitConfig *c)
{
  if(!c||(c->limit_policy!=PURE_PURSUIT_POLICY_LEGACY&&c->limit_policy!=PURE_PURSUIT_POLICY_XBOX_FAST))return false;
  const bool xbox=c->limit_policy==PURE_PURSUIT_POLICY_XBOX_FAST;
  if(c->adaptive_speed){
    if(!xbox||!Range(c->lookahead_time_s,.2f,2)||!Range(c->max_lookahead_m,c->lookahead_m,1)||
        !Range(c->approach_distance_m,.2f,1)||!Range(c->approach_speed_mps,.02f,ACAR_XBOX_APPROACH_SPEED_MPS)||
        !Range(c->brake_margin_m,.01f,.1f))return false;
  }else if(c->lookahead_time_s!=0||c->max_lookahead_m!=0||c->approach_distance_m!=0||
      c->approach_speed_mps!=0||c->brake_margin_m!=0||
      (xbox&&c->cruise_speed_mps>ACAR_XBOX_APPROACH_SPEED_MPS))return false;
  return Range(c->cruise_speed_mps,.02f,xbox?ACAR_XBOX_CRUISE_SPEED_MPS:.12f)&&Range(c->lookahead_m,.10f,.50f)&&
    Range(c->track_m,.05f,.5f)&&Range(c->wheel_diameter_m,.02f,.2f)&&
    Range(c->max_wheel_rpm,1,xbox?ACAR_XBOX_MAX_WHEEL_RPM:45)&&Range(c->max_turn_rad_s,.05f,.6f)&&
    Range(c->linear_accel_mps2,.02f,.5f)&&Range(c->angular_accel_rad_s2,.1f,2)&&
    Range(c->goal_tolerance_m,.005f,.05f)&&Range(c->max_cross_track_m,.03f,.3f)&&
    Range(c->start_tolerance_m,.01f,.15f)&&Range(c->max_start_heading_rad,.1f,pi/3)&&
    Range(c->coordinate_limit_m,3,AC_ROUTE_MAX_COORD_MM/1000.0f)&&
    Range(c->path_length_limit_m,5,AC_ROUTE_MAX_TAUGHT_LENGTH_MM/1000.0f);
}
bool PurePursuit_Load(PurePursuit *p,const PurePursuitConfig *config,
    const PurePursuitPoint *points,unsigned count)
{
  if(!p)return false;
  PurePursuit candidate={0};
  candidate.config=config?*config:PurePursuitConfig_Default();
  if(!PurePursuitConfig_Valid(&candidate.config))return Fail(p,PURE_PURSUIT_REASON_CONFIG);
  if(!points||count<2||count>PURE_PURSUIT_MAX_POINTS)return Fail(p,PURE_PURSUIT_REASON_PATH);
  candidate.count=count;
  for(unsigned i=0;i<count;i++){
    const float limit=candidate.config.coordinate_limit_m;
    if(!Range(points[i].x_m,-limit,limit)||!Range(points[i].y_m,-limit,limit))return Fail(p,PURE_PURSUIT_REASON_PATH);
    candidate.points[i]=points[i];
    if(i){
      const float length=hypotf(points[i].x_m-points[i-1].x_m,points[i].y_m-points[i-1].y_m);
      /* Commands use integer millimetres; 1um slack absorbs float conversion. */
      if(!isfinite(length)||length<.000999f)return Fail(p,PURE_PURSUIT_REASON_PATH);
      candidate.cumulative_m[i]=candidate.cumulative_m[i-1]+length;
    }
  }
  candidate.total_length_m=candidate.cumulative_m[count-1];
  /* A whole route must not fit inside its finish tolerance at the start. */
  if(candidate.total_length_m<2*candidate.config.goal_tolerance_m||
      candidate.total_length_m>candidate.config.path_length_limit_m)
    return Fail(p,PURE_PURSUIT_REASON_PATH);
  candidate.remaining_m=candidate.total_length_m;
  candidate.state=PURE_PURSUIT_READY;
  *p=candidate;return true;
}
bool PurePursuit_Start(PurePursuit *p,float x,float y,float yaw)
{
  if(!p||p->count<2||p->count>PURE_PURSUIT_MAX_POINTS||
      (p->state!=PURE_PURSUIT_READY&&p->state!=PURE_PURSUIT_STOPPED&&p->state!=PURE_PURSUIT_COMPLETE))return false;
  Zero(p);
  if(!Pose(&p->config,x,y,yaw)){p->reason=PURE_PURSUIT_REASON_POSE;return false;}
  if(hypotf(x-p->points[0].x_m,y-p->points[0].y_m)>p->config.start_tolerance_m){
    p->reason=PURE_PURSUIT_REASON_ALIGNMENT;return false;
  }
  const float heading=atan2f(p->points[1].y_m-p->points[0].y_m,p->points[1].x_m-p->points[0].x_m);
  if(fabsf(remainderf(heading-yaw,2*pi))>p->config.max_start_heading_rad){
    p->reason=PURE_PURSUIT_REASON_ALIGNMENT;return false;
  }
  p->segment=0;p->progress_m=p->cross_track_m=p->curvature=0;
  p->remaining_m=p->total_length_m;
  p->goal_distance_m=hypotf(x-p->points[p->count-1].x_m,y-p->points[p->count-1].y_m);
  p->target_x_m=p->points[0].x_m;p->target_y_m=p->points[0].y_m;
  p->state=PURE_PURSUIT_RUNNING;p->reason=PURE_PURSUIT_REASON_NONE;return true;
}
void PurePursuit_Stop(PurePursuit *p)
{
  if(!p)return;
  Zero(p);
  if(p->state!=PURE_PURSUIT_FAULT){p->state=PURE_PURSUIT_STOPPED;p->reason=PURE_PURSUIT_REASON_NONE;}
}
static float Projection(const PurePursuit *p,unsigned segment,float x,float y)
{
  const PurePursuitPoint a=p->points[segment],b=p->points[segment+1];
  const float dx=b.x_m-a.x_m,dy=b.y_m-a.y_m;
  return ((x-a.x_m)*dx+(y-a.y_m)*dy)/(dx*dx+dy*dy);
}
static PurePursuitPoint PointAt(const PurePursuit *p,float distance)
{
  unsigned segment=p->segment;
  while(segment+2<p->count&&p->cumulative_m[segment+1]<distance)segment++;
  const float fraction=Clamp((distance-p->cumulative_m[segment])/
    (p->cumulative_m[segment+1]-p->cumulative_m[segment]),0,1);
  return (PurePursuitPoint){p->points[segment].x_m+fraction*(p->points[segment+1].x_m-p->points[segment].x_m),
    p->points[segment].y_m+fraction*(p->points[segment+1].y_m-p->points[segment].y_m)};
}
static PurePursuitPoint Lookahead(const PurePursuit *p,float x,float y,float radius)
{
  const double radius2=(double)radius*radius;
  for(unsigned segment=p->segment;segment+1<p->count;segment++){
    const PurePursuitPoint a=p->points[segment],b=p->points[segment+1];
    /* Preserve the small lookahead circle when a segment spans 100m: float
     * cancellation in bb*bb-4*aa*cc otherwise distorts its intersections. */
    const double dx=(double)b.x_m-a.x_m,dy=(double)b.y_m-a.y_m;
    const double rx=(double)a.x_m-x,ry=(double)a.y_m-y;
    const double aa=dx*dx+dy*dy,bb=2*(rx*dx+ry*dy),cc=rx*rx+ry*ry-radius2;
    const double discriminant=bb*bb-4*aa*cc;
    if(discriminant<0)continue;
    const double root=sqrt(fmax(0,discriminant));
    const double candidates[2]={(-bb-root)/(2*aa),(-bb+root)/(2*aa)};
    for(unsigned i=0;i<2;i++){
      const double fraction=candidates[i];
      if(fraction>=0&&fraction<=1 && p->cumulative_m[segment]+
          fraction*(p->cumulative_m[segment+1]-p->cumulative_m[segment])>p->progress_m+.000001f)
        return (PurePursuitPoint){(float)(a.x_m+fraction*dx),(float)(a.y_m+fraction*dy)};
    }
  }
  /* Near the end there is no circle exit: chase the endpoint. If a tiny
   * loop stays wholly inside the circle, retain path order via arc distance. */
  return PointAt(p,fminf(p->total_length_m,p->progress_m+radius));
}
/* v^2 + 2*a*reaction*v <= exit^2 + 2*a*d, with distance reserved for
 * one control step, actuator response and the configured geometric margin.
 * Solve for the candidate velocity directly: using the preceding command in
 * the reserve oscillates near zero. This is a command envelope, not a claim
 * about available tyre friction or measured braking. */
static float BrakingLimit(const PurePursuit *p,float remaining,float boundary,float exit_speed,float dt)
{
  const PurePursuitConfig *c=&p->config;
  const float available=fmaxf(0,remaining-boundary-c->brake_margin_m);
  const float reaction_accel=c->linear_accel_mps2*(.2f+dt);
  return fmaxf(exit_speed,sqrtf(reaction_accel*reaction_accel+exit_speed*exit_speed+
    2*c->linear_accel_mps2*available)-reaction_accel);
}
static float AdaptiveLookahead(const PurePursuit *p,float remaining,float heading_error)
{
  const PurePursuitConfig *c=&p->config;
  const float nominal=Clamp(c->lookahead_m+c->lookahead_time_s*p->command_speed_mps,
    c->lookahead_m,c->max_lookahead_m);
  const float approach=Clamp((remaining-c->approach_distance_m)/c->max_lookahead_m,0,1);
  const float alignment=Clamp((.35f-fabsf(heading_error))/.25f,0,1);
  return c->lookahead_m+(nominal-c->lookahead_m)*fminf(approach,alignment);
}
bool PurePursuit_Step(PurePursuit *p,float x,float y,float yaw,float dt)
{
  if(!p)return false;
  if(p->state!=PURE_PURSUIT_RUNNING){Zero(p);return false;}
  if(!PurePursuitConfig_Valid(&p->config))return Fail(p,PURE_PURSUIT_REASON_CONFIG);
  if(!Range(dt,.001f,.03f))return Fail(p,PURE_PURSUIT_REASON_TIMING);
  if(!Pose(&p->config,x,y,yaw))return Fail(p,PURE_PURSUIT_REASON_POSE);
  if(p->count<2||p->count>PURE_PURSUIT_MAX_POINTS||p->segment+1>=p->count)
    return Fail(p,PURE_PURSUIT_REASON_PATH);
  float fraction=Projection(p,p->segment,x,y);
  while(fraction>=1 && p->segment+2<p->count){
    p->segment++;fraction=Projection(p,p->segment,x,y);
  }
  const PurePursuitPoint a=p->points[p->segment],b=p->points[p->segment+1];
  const float dx=b.x_m-a.x_m,dy=b.y_m-a.y_m,length=p->cumulative_m[p->segment+1]-p->cumulative_m[p->segment];
  const float u=Clamp(fraction,0,1),nearest_x=a.x_m+u*dx,nearest_y=a.y_m+u*dy;
  p->cross_track_m=(dx*(y-a.y_m)-dy*(x-a.x_m))/length;
  if(hypotf(x-nearest_x,y-nearest_y)>p->config.max_cross_track_m)
    return Fail(p,PURE_PURSUIT_REASON_DEVIATION);
  p->progress_m=fmaxf(p->progress_m,p->cumulative_m[p->segment]+u*length);
  p->remaining_m=fmaxf(0,p->total_length_m-p->progress_m);
  p->goal_distance_m=hypotf(x-p->points[p->count-1].x_m,y-p->points[p->count-1].y_m);
  if(p->remaining_m<=p->config.goal_tolerance_m && p->goal_distance_m<=p->config.goal_tolerance_m){
    Zero(p);p->state=PURE_PURSUIT_COMPLETE;p->reason=PURE_PURSUIT_REASON_NONE;return true;
  }
  if(p->segment+2==p->count && fraction>=1 && p->goal_distance_m>p->config.goal_tolerance_m)
    return Fail(p,PURE_PURSUIT_REASON_OVERSHOOT);
  const bool adaptive=p->config.adaptive_speed;
  const float leg_remaining=fmaxf(0,p->cumulative_m[p->segment+1]-p->progress_m);
  const float heading_error=remainderf(atan2f(dy,dx)-yaw,2*pi);
  const float lookahead=adaptive?AdaptiveLookahead(p,leg_remaining,heading_error):p->config.lookahead_m;
  const PurePursuitPoint target=Lookahead(p,x,y,lookahead);
  p->target_x_m=target.x_m;p->target_y_m=target.y_m;
  const float tx=target.x_m-x,ty=target.y_m-y,cosine=cosf(yaw),sine=sinf(yaw);
  const float forward=cosine*tx+sine*ty,lateral=-sine*tx+cosine*ty,distance2=tx*tx+ty*ty;
  if(forward<-.000001f||distance2<.00000001f)return Fail(p,PURE_PURSUIT_REASON_ALIGNMENT);
  p->curvature=2*lateral/distance2;
  float speed=p->config.cruise_speed_mps*Clamp(p->remaining_m/p->config.lookahead_m,0,1);
  speed=fmaxf(fminf(.02f,p->config.cruise_speed_mps),speed);
  if(adaptive){
    speed=fminf(p->config.cruise_speed_mps,
      BrakingLimit(p,leg_remaining,p->config.approach_distance_m,p->config.approach_speed_mps,dt));
    const float stop_limit=BrakingLimit(p,leg_remaining,p->config.goal_tolerance_m,0,dt);
    speed=fminf(speed,fmaxf(.02f,stop_limit));
    /* Return to the slow regime for steering corrections and sharp bends.
     * The heading gate also prevents a large lookahead hiding yaw error. */
    const float aligned=Clamp((.35f-fabsf(heading_error))/.25f,0,1);
    speed=fminf(speed,p->config.approach_speed_mps+
      (p->config.cruise_speed_mps-p->config.approach_speed_mps)*aligned);
    if(fabsf(p->curvature)>.000001f)
      speed=fminf(speed,sqrtf(.15f/fabsf(p->curvature)));
  }
  /* First constrain the desired pair to the forward-only feasible region. */
  float turn=Clamp(speed*p->curvature,-2*speed/p->config.track_m,2*speed/p->config.track_m);
  const float rpm_per_mps=60/(pi*p->config.wheel_diameter_m),half_track=p->config.track_m*.5f;
  const float largest_wheel=speed+fabsf(turn)*half_track;
  float scale=fminf(1,p->config.max_wheel_rpm/(largest_wheel*rpm_per_mps));
  if(fabsf(turn)>p->config.max_turn_rad_s)scale=fminf(scale,p->config.max_turn_rad_s/fabsf(turn));
  speed*=scale;turn*=scale;
  /* A common interpolation factor limits both accelerations. Convexity keeps
   * every intermediate pair inside all speed, turn and forward-only limits. */
  const float dv=speed-p->command_speed_mps,dw=turn-p->command_turn_rad_s;
  float alpha=1;
  if(fabsf(dv)>0)alpha=fminf(alpha,p->config.linear_accel_mps2*dt/fabsf(dv));
  if(fabsf(dw)>0)alpha=fminf(alpha,p->config.angular_accel_rad_s2*dt/fabsf(dw));
  p->command_speed_mps+=alpha*dv;p->command_turn_rad_s+=alpha*dw;
  if(adaptive){
    /* Angular slew must never postpone the already anticipated braking
     * envelope. Normal straight braking follows the configured acceleration;
     * an abrupt pose correction may demand a lower command immediately. */
    if(p->command_speed_mps>speed){
      const float ratio=speed/p->command_speed_mps;
      p->command_speed_mps=speed;p->command_turn_rad_s*=ratio;
    }
  }
  p->target_rpm[0]=p->target_rpm[2]=Clamp((p->command_speed_mps-half_track*p->command_turn_rad_s)*rpm_per_mps,0,p->config.max_wheel_rpm);
  p->target_rpm[1]=p->target_rpm[3]=Clamp((p->command_speed_mps+half_track*p->command_turn_rad_s)*rpm_per_mps,0,p->config.max_wheel_rpm);
  return true;
}
