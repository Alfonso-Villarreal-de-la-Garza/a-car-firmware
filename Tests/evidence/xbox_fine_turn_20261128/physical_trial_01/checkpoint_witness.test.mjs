import assert from 'node:assert/strict';
import test from 'node:test';
import { analyzeWitness } from './checkpoint_witness.mjs';
import { remoteWire } from '../../../../telemetry_hub/public/remote-control.js';
import { routeSnapshotChecksum } from '../../../../telemetry_hub/public/route-viewer.js';
import { pathChecksum } from '../../../../telemetry_hub/public/pursuit-ui.js';
const points=[[0,0],[351,-161],[836,-184],[705,447],[72,436]];
function frame(seq,phase,segment,point,frameId=2,xOffset=0){
  const time=1000+seq*200,[x,y]=points[point],state=phase===5?2:1;
  const route={boot_id:91,frame_seq:frameId,car_session:42,revision:8,seq,time_ms:time,count:5,home_heading_mdeg:50,flags:1,points_mm:points,age_ms:0};route.checksum32=routeSnapshotChecksum(route);
  const runtime=pathChecksum({frameSequence:frameId,token:8,points:points.map(([x,y])=>({x,y})),speedMmps:250,lookaheadMm:200,homeHeadingMdeg:50});
  const counts=`t=${time} LF=0 A/B=0/0 err=0 | RF=0 A/B=0/0 err=0 | LB=0 A/B=0/0 err=0 | RB=0 A/B=0/0 err=0`;
  return JSON.stringify({bridge:'espnow',receiver_session:70,publication_sequence:seq,transport_age_ms:0,snapshot:{schema:1,session:42,sequence:seq,age_ms:0,route,lines:[counts,'control state=0 faults=0 drivers=0 valid=15 rpm_milli=0,0,0,0 duty_milli=0,0,0,0 cpr_milli=1132100,1132100,1132100,1132100 sign=-1,1,-1,1'],
    navigation:{autonomy:{wire:remoteWire(`N1,91,${frameId},${seq},${time},${state},0,${phase===5?47:23},${x+xOffset},${y},50,3000,0,0,0,0,0,3000`),age_ms:0}},
    path:{wire:remoteWire(`Q1,91,${frameId},${seq},${time},2,8,5,${segment},0,0,0,0,3000,0,${runtime},${phase===5?0:2},${phase},50`),age_ms:0}}});
}
const sequence=[[3,4,4],[2,0,0],[1,0,0],[2,1,1],[1,1,1],[2,2,2],[1,2,2],[2,3,3],[1,3,3],[2,4,4],[1,4,4],[4,4,0],[5,4,0]];
test('exact coherent N1 establishes all six transition witnesses without P1 or intermediate disarmed flags',()=>{
  const a=analyzeWitness(sequence.map(([p,s,v],i)=>frame(i+1,p,s,v)).join('\n')+'\n'),m=a.missions[0];
  assert.deepEqual(m.observed_checkpoint_order,[1,2,3,4,5,1]);assert(m.all_expected_checkpoint_transitions_within_estimated_tolerance);
  assert(m.checkpoint_witnesses.every(v=>v.n1_flags===23));assert(m.completion.zero_outputs_observed_after_completion);
  assert.notEqual(m.canonical_route_checksum32,m.runtime_q1_checksum32);assert.match(a.quiet_observation,/not independently measured/);
});
test('transition with distant N1 cannot validate checkpoint arrival',()=>{
  const a=analyzeWitness(sequence.map(([p,s,v],i)=>frame(i+1,p,s,v,2,i===3?100:0)).join('\n')+'\n'),m=a.missions[0];
  assert.equal(m.checkpoint_witnesses[1].within31mm_including_quantization,false);
  assert.equal(m.all_expected_checkpoint_transitions_within_estimated_tolerance,false);
});
test('a reset or lone segment cannot fill missing visits',()=>{
  const a=analyzeWitness(frame(1,1,2,2)+'\n'+frame(2,5,4,0,3)+'\n');
  assert(a.missions.every(m=>!m.completion&&!m.all_expected_checkpoint_transitions_within_estimated_tolerance));
  const b=analyzeWitness(frame(1,1,2,2)+'\n'+frame(2,5,4,0)+'\n');
  assert.deepEqual(b.missions[0].observed_checkpoint_order,[]);assert.equal(b.missions[0].all_expected_checkpoint_transitions_within_estimated_tolerance,false);
});
