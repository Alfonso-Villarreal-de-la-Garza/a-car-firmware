export const channels = ["lf", "rf", "lb", "rb"];
export const countsPerTurn = 1132.1;

export function parseSensorFrame(line) {
  const match = /^sensor t=(\d+) (?:yaw=(na|[+-]?\d+(?:\.\d+)?)|x=(?:na|-?\d+(?:\.\d+)?) y=(?:na|-?\d+(?:\.\d+)?)) front=(na|noecho|\d+(?:\.\d+)?)$/.exec(line.trim());
  if (!match || Number(match[1]) > 0xffffffff) return null;
  const yaw = !match[2] || match[2] === "na" ? null : Number(match[2]);
  const front = match[3] === "na" || match[3] === "noecho" ? match[3] : Number(match[3]);
  if ((yaw !== null && !Number.isFinite(yaw)) ||
      (typeof front === "number" && (!Number.isFinite(front) || front <= 0))) return null;
  const headingError = yaw === null ? null : ((yaw % 360 + 540) % 360) - 180;
  return { headingError, front };
}

export function parseFrame(line) {
  const prefix = /^(?:t=(\d+) )?(.*)$/.exec(line.trim());
  if (!prefix) return null;
  const time = prefix[1] === undefined ? null : Number(prefix[1]);
  if (time !== null && time > 0xffffffff) return null;

  const groups = prefix[2].split(" | ");
  if (groups.length !== channels.length) return null;
  const readings = {};
  for (const [index, channel] of channels.entries()) {
    const match = /^(LF|RF|LB|RB)=(-?\d+) A\/B=([01])\/([01]) err=(\d+)$/.exec(groups[index]);
    if (!match || match[1].toLowerCase() !== channel) return null;
    const counts = Number(match[2]);
    const errors = Number(match[5]);
    if (!Number.isSafeInteger(counts) || errors > 0xffffffff) return null;
    readings[channel] = { counts, ab: `${match[3]}/${match[4]}`, errors };
  }
  return { time, readings };
}

export function rpmBetween(previous, current, channel) {
  if (!previous || previous.time === null || current.time === null) return null;
  const elapsed = (current.time - previous.time) >>> 0;
  const before = previous.readings[channel];
  const after = current.readings[channel];
  if (elapsed === 0 || elapsed > 5000 || after.errors !== before.errors) return null;
  return (after.counts - before.counts) * 60000 / (countsPerTurn * elapsed);
}

export function lineReader(onLine) {
  let pending = "";
  let discard = false;
  return (text) => {
    const lines = text.split("\n");
    for (const line of lines.slice(0, -1)) {
      if (!discard && pending.length + line.length <= 256) onLine(pending + line);
      pending = "";
      discard = false;
    }
    if (discard) return;
    pending += lines.at(-1);
    if (pending.length > 256) {
      pending = "";
      discard = true;
    }
  };
}
