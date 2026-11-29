// Supplemental passive witness; never opens a port or alters the base analyzer.
import fs from 'node:fs/promises';
import path from 'node:path';
import { createHash } from 'node:crypto';
import { fileURLToPath } from 'node:url';
import { parseEspNowEnvelope } from '../../../../telemetry_hub/public/espnow.js';
import { parseAutonomyFrame } from '../../../../telemetry_hub/public/autonomy-ui.js';
import { parsePathFrame,pathChecksum } from '../../../../telemetry_hub/public/pursuit-ui.js';
import { validateRouteSnapshot } from '../../../../telemetry_hub/public/route-viewer.js';
import { parseControlFrame,parseFrame } from '../../../../telemetry_hub/public/telemetry.js';

const newer=(a,b)=>a!==b&&((a-b)>>>0)<0x80000000;
const delta=(a,b)=>(a-b)|0;
const sha=bytes=>createHash('sha256').update(bytes).digest('hex');
const wrap=deg=>((deg+180)%360+360)%360-180;

export function analyzeWitness(text){
  const result={scope:'Supplemental passive checkpoint evidence from coherent exact N1 pose and explicit Q1 transitions. No P1 interpolation, no physical accuracy claim.',
    hardware_access:false,commands_sent:[],p1_required:false,cross_epoch_comparisons:false,
    quiet_observation:'The500ms checkpoint-rest gate is inferred from the audited PathMission transition contract. It was not independently measured over radio. N1 quiet bits refer to AutonomyQuiet/disarmed state and are not required at intermediate vertices.',
    checksums:'Canonical route R1/V1 FNV and runtime Q1 FNV have different word layouts; each is validated separately.',
    lines:0,valid_envelopes:0,invalid_envelopes:0,missing_n1_q1_publications:0,crc_rejections:0,canonical_route_rejections:0,coherence_rejections:0,runtime_checksum_rejections:0,partial_tail_ignored:false,missions:[]};
  const lines=text.split('\n');if(lines.at(-1)!==''){lines.pop();result.partial_tail_ignored=true;}else lines.pop();
  const routes=new Map(),groups=new Map(),envelopeSeq=new Map();
  for(let i=0;i<lines.length;i++){
    result.lines++;const raw=lines[i].replace(/\r$/,'').trim();if(!raw.startsWith('{'))continue;
    const env=parseEspNowEnvelope(raw);if(!env){result.invalid_envelopes++;continue;}result.valid_envelopes++;
    const s=env.snapshot,pubkey=`${env.receiverSession}:${s.session}`,last=envelopeSeq.get(pubkey);
    if(last!==undefined&&!newer(env.publicationSequence,last))continue;envelopeSeq.set(pubkey,env.publicationSequence);
    const route=s.route?validateRouteSnapshot(s.route):null;
    if(s.route&&!route)result.canonical_route_rejections++;
    if(route&&route.car_session===s.session)routes.set(`${s.session}:${route.boot_id}:${route.frame_seq}:${route.revision}`,route);
    if(typeof s.navigation?.autonomy?.wire!=='string'||typeof s.path?.wire!=='string'){result.missing_n1_q1_publications++;continue;}
    const n=parseAutonomyFrame(s.navigation.autonomy.wire),q=parsePathFrame(s.path.wire);
    if(!n||!q){result.crc_rejections++;continue;}
    if(n.bootId!==q.bootId||n.frameSequence!==q.frameSequence||n.sequence!==q.sequence||n.timeMs!==q.timeMs){result.coherence_rejections++;continue;}
    if(env.transportAgeMs+(s.navigation.autonomy.age_ms??0)>=600||env.transportAgeMs+(s.path.age_ms??0)>=600||(n.flags&7)!==7)continue;
    const r=routes.get(`${s.session}:${q.bootId}:${q.frameSequence}:${q.token}`);
    if(!r||r.count!==q.count||q.count<2||r.home_heading_mdeg!==q.homeHeadingMdeg)continue;
    const expected=pathChecksum({frameSequence:r.frame_seq,token:q.token,points:r.points_mm.map(([x,y])=>({x,y})),speedMmps:250,lookaheadMm:200,homeHeadingMdeg:r.home_heading_mdeg});
    if(q.checksum!==expected){result.runtime_checksum_rejections++;continue;}
    const key=`${s.session}:${n.bootId}:${n.frameSequence}:${q.token}`;
    if(!groups.has(key))groups.set(key,{route:r,records:[],last:null});const group=groups.get(key);
    if(group.last&&!newer(q.sequence,group.last))continue;group.last=q.sequence;
    const control=Array.isArray(s.lines)?s.lines.map(parseControlFrame).find(Boolean):null;
    const wheel=Array.isArray(s.lines)?s.lines.map(parseFrame).find(Boolean):null;
    group.records.push({line:i+1,n,q,control,control_stm_ms:wheel?.time??null,control_age_ms:s.age_ms+env.transportAgeMs,
      n1_age_ms:s.navigation.autonomy.age_ms+env.transportAgeMs,q1_age_ms:s.path.age_ms+env.transportAgeMs});
  }
  for(const group of groups.values()){
    let active=null,previous=null;
    for(const record of group.records){
      const {n,q}=record;
      if(!active&&n.state===1&&q.owner===2){active={route:group.route,records:[],start:record,visits:[],transitions:[],completion:null,fault:null};previous=null;}
      if(!active)continue;
      active.records.push(record);
      if(!previous||previous.q.phase!==q.phase||previous.q.segment!==q.segment||previous.n.state!==n.state){
        active.transitions.push({line:record.line,stm_ms:q.timeMs,state:n.state,reason:n.reason,phase:q.phase,segment:q.segment,owner:q.owner,
          x_mm:n.xMm,y_mm:n.yMm,yaw_mdeg:n.headingMdeg,flags:n.flags});
        let checkpoint=null;
        if(previous?.q.phase===3&&previous.q.segment===q.count-1&&[1,2].includes(q.phase)&&q.segment===0)checkpoint=0;
        else if(previous?.q.phase===1&&[1,2].includes(q.phase)&&q.segment===previous.q.segment+1)checkpoint=previous.q.segment+1;
        else if(previous?.q.phase===1&&previous.q.segment===q.count-1&&[4,5].includes(q.phase)&&q.segment===q.count-1)checkpoint=0;
        if(checkpoint!==null){
          const point=group.route.points_mm[checkpoint],distanceMm=Math.hypot(n.xMm-point[0],n.yMm-point[1]);
          active.visits.push({checkpoint:checkpoint+1,line:record.line,stm_ms:q.timeMs,from_phase:previous.q.phase,to_phase:q.phase,
            from_segment:previous.q.segment,to_segment:q.segment,canonical_point_mm:point,n1_exact_pose_mm:[n.xMm,n.yMm],n1_yaw_mdeg:n.headingMdeg,
            estimated_distance_mm:distanceMm,within31mm_including_quantization:distanceMm<=31,
            n1_q1_sequence:q.sequence,n1_flags:n.flags,
            evidence:'Distinct permitted phase/segment transition plus exact coherent N1 estimated XY; no visit inferred merely from segment number. Internal500ms rest is source-contract evidence, not independent physical measurement.'});
        }
      }
      if(n.state===2&&q.phase===5){active.completion=record;}
      if(n.state===4){active.fault=record;}
      previous=record;
      if(active.completion||active.fault||n.state===3){
        const validVisits=active.visits.filter(v=>v.within31mm_including_quantization),order=validVisits.map(v=>v.checkpoint),expectedOrder=[...Array(q.count)].map((_,j)=>j+1).concat(1);
        const complete=active.completion;
        const stop=complete?group.records.find(r=>r.line>=complete.line&&r.control&&r.control_age_ms<1000&&r.control.state===0&&r.control.faults===0&&r.control.drivers===0&&
          Object.values(r.control.readings).every(w=>w.dutyMilli===0)&&r.control_stm_ms!==null&&delta(r.control_stm_ms,complete.q.timeMs)>=0):null;
        const home=group.route.points_mm[0];
        result.missions.push({boot_id:n.bootId,frame_seq:n.frameSequence,car_session:group.route.car_session,route_revision:q.token,point_count:q.count,
          route_points_mm:group.route.points_mm,home_heading_mdeg:group.route.home_heading_mdeg,canonical_route_checksum32:group.route.checksum32,runtime_q1_checksum32:q.checksum,
          first_running_stm_ms:active.start.q.timeMs,last_observed_stm_ms:q.timeMs,observed_elapsed_s:delta(q.timeMs,active.start.q.timeMs)/1000,
          transitions:active.transitions,checkpoint_witnesses:active.visits,expected_checkpoint_order:expectedOrder,observed_checkpoint_order:order,
          all_expected_checkpoint_transitions_within_estimated_tolerance:order.length===expectedOrder.length&&order.every((v,j)=>v===expectedOrder[j]),
          completion:complete?{line:complete.line,stm_ms:complete.q.timeMs,state:complete.n.state,phase:complete.q.phase,owner:complete.q.owner,
            n1_exact_x_m:complete.n.xMm/1000,n1_exact_y_m:complete.n.yMm/1000,n1_exact_yaw_deg:complete.n.headingMdeg/1000,
            estimated_position_error_m:Math.hypot(complete.n.xMm-home[0],complete.n.yMm-home[1])/1000,
            estimated_heading_error_deg:wrap((complete.n.headingMdeg-group.route.home_heading_mdeg)/1000),
            n1_disarmed_quiet_bits_observed:(complete.n.flags&40)===40,zero_outputs_observed_after_completion:Boolean(stop),
            zero_outputs:stop?{line:stop.line,control_stm_ms:stop.control_stm_ms,state:stop.control.state,faults:stop.control.faults,drivers:stop.control.drivers,valid:stop.control.valid,
              rpm:Object.values(stop.control.readings).map(w=>w.rpm),duty_milli:Object.values(stop.control.readings).map(w=>w.dutyMilli)}:null}:null,
          fault:active.fault?{line:active.fault.line,stm_ms:active.fault.q.timeMs,reason:active.fault.n.reason}:null,
          limitation:'Functional firmware checkpoint/COMPLETE evidence with fused estimates only; no external precision, physical distance, current, or repeated-run accuracy is inferred.'});
        active=null;previous=null;
      }
    }
    if(active)result.missions.push({boot_id:active.start.n.bootId,frame_seq:active.start.n.frameSequence,car_session:group.route.car_session,route_revision:group.route.revision,point_count:group.route.count,status:'running or terminal transition not yet captured',checkpoint_witnesses:active.visits,completion:null});
  }
  return result;
}

if(process.argv[1]&&path.resolve(process.argv[1])===fileURLToPath(import.meta.url)){
  const input=process.argv[2],output=process.argv[3];
  if(!input||!output)throw Error('Usage: node checkpoint_witness.mjs INPUT.log OUTPUT.json');
  const data=await fs.readFile(input),result=analyzeWitness(data.toString('utf8'));
  result.input={path:path.resolve(input),bytes:data.length,sha256:sha(data),analyzed_utc:new Date().toISOString()};
  const root=fileURLToPath(new URL('../../../../',import.meta.url));
  const sources=['acar_control/path_mission.c','acar_control/main.c','shared/AcControlProtocol/src/AcControlProtocol.h','shared/AcRouteProtocol/src/AcRouteProtocol.h',
    'telemetry_hub/public/espnow.js','telemetry_hub/public/autonomy-ui.js','telemetry_hub/public/pursuit-ui.js','telemetry_hub/public/route-viewer.js',
    'docs/PURE_PURSUIT_TEACH_REPEAT.md','docs/CONTROL_ANGULAR_PID.md'];
  result.examined_source_hashes={};for(const name of sources){try{result.examined_source_hashes[name]=sha(await fs.readFile(path.join(root,name)));}catch{result.examined_source_hashes[name]=null;}}
  result.analyzer_sha256=sha(await fs.readFile(fileURLToPath(import.meta.url)));
  await fs.mkdir(path.dirname(path.resolve(output)),{recursive:true});await fs.writeFile(output,JSON.stringify(result,null,2)+'\n');
  console.log(JSON.stringify({envelopes:result.valid_envelopes,invalid:result.invalid_envelopes,crc_rejections:result.crc_rejections,route_rejections:result.canonical_route_rejections,
    missions:result.missions.map(m=>({boot:m.boot_id,frame:m.frame_seq,count:m.point_count,order:m.observed_checkpoint_order,all:m.all_expected_checkpoint_transitions_within_estimated_tolerance,complete:Boolean(m.completion),stop:m.completion?.zero_outputs_observed_after_completion})),output}));
}
