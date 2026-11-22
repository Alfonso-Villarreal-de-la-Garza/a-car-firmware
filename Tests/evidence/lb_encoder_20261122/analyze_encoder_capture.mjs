// Executed originally from build/analyze_encoder_capture.mjs. This archived
// copy locates the same firmware workspace; telemetry_hub must be checked out.
import { readFileSync, writeFileSync, existsSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { dirname, join, parse as parsePath } from 'node:path';
import { fileURLToPath, pathToFileURL } from 'node:url';
let workspace = dirname(fileURLToPath(import.meta.url));
while (!existsSync(join(workspace,'telemetry_hub/public/telemetry.js'))) {
  if(workspace===parsePath(workspace).root)throw new Error('Firmware workspace with telemetry_hub checkout not found');
  workspace=dirname(workspace);
}
const { parseFrame, parseControlFrame, parsePidFrame, channels } = await import(pathToFileURL(join(workspace,'telemetry_hub/public/telemetry.js')));
const { parseDiagnosticFrame } = await import(pathToFileURL(join(workspace,'telemetry_hub/public/diagnostics.js')));
for (const file of process.argv.slice(2)) {
  if(!/\.log$/i.test(file))throw new Error('Input must be a .log; original input files are never overwritten');
  const raw = readFileSync(file), lines = raw.toString('ascii').split('\n').slice(0,-1);
  let groups=[], pending=null, previousTime=null, prefix=0, diagnostics=[], identities=[];
  for (const [index, line] of lines.entries()) {
    const frame = parseFrame(line);
    if (frame?.time !== null && frame) {
      if (previousTime !== null && (((frame.time-previousTime)>>>0)===0 || ((frame.time-previousTime)>>>0)>1000)) {
        groups=[]; diagnostics=[]; identities=[]; prefix=index;
      }
      previousTime=frame.time; pending={frame}; continue;
    }
    const control=parseControlFrame(line);
    if(control && pending){pending.control=control;continue;}
    const pid=parsePidFrame(line);
    if(pid && pending?.control && pid.time===pending.frame.time){groups.push({...pending,pid});pending=null;continue;}
    const diagnostic=parseDiagnosticFrame(line);
    if(diagnostic)diagnostics.push(diagnostic);
    if(line.startsWith('identity '))identities.push(line.trim());
  }
  const result={file,sha256:createHash('sha256').update(raw).digest('hex'),
    scope:'Final contiguous group segment; incomplete groups rejected; source log preserved',
    prefix_lines_excluded:prefix,groups:groups.length,
    first_ms:groups[0]?.frame.time,last_ms:groups.at(-1)?.frame.time,
    identity:identities.at(-1),latest_diagnostic:diagnostics.at(-1),
    states:[...new Set(groups.map(g=>g.control.state))],faults:[...new Set(groups.map(g=>g.control.faults))],
    drivers:[...new Set(groups.map(g=>g.control.drivers))],valid:[...new Set(groups.map(g=>g.control.valid))],
    all_duty_zero:groups.length>0&&groups.every(g=>channels.every(c=>g.control.readings[c].dutyMilli===0)),
    wheels:Object.fromEntries(channels.map(c=>{
      const counts=groups.map(g=>g.frame.readings[c].counts),rpm=groups.map(g=>g.control.readings[c].rpm).filter(v=>v!==null);
      const deltas=counts.slice(1).map((v,i)=>v-counts[i]);
      return[c,{count_min:Math.min(...counts),count_max:Math.max(...counts),net_counts:counts.at(-1)-counts[0],
        absolute_sampled_travel:deltas.reduce((s,d)=>s+Math.abs(d),0),positive_changes:deltas.filter(d=>d>0).length,
        negative_changes:deltas.filter(d=>d<0).length,ab:[...new Set(groups.map(g=>g.frame.readings[c].ab))],
        errors:[...new Set(groups.map(g=>g.frame.readings[c].errors))],rpm_min:Math.min(...rpm),rpm_max:Math.max(...rpm)}];
    }))};
  writeFileSync(file.replace(/\.log$/,'_encoders.json'),JSON.stringify(result,null,2)+'\n');
  console.log(JSON.stringify(result));
}
