// Turns one telemetry line from the drone into an object.
// Line: T,seq,thermalOk,maxTemp,gpsFix,lat,lon,sats,uptime,t0,...,t63*CS

function xorChecksum(text) {
  let checksum = 0;
  for (let i = 0; i < text.length; i++) checksum ^= text.charCodeAt(i);
  return checksum;
}

function parseLine(line) {
  line = line.trim();
  const star = line.lastIndexOf('*');
  if (star < 0) return { ok: false, error: 'no checksum' };

  const body = line.slice(0, star);
  const given = line.slice(star + 1);
  if (!/^[0-9A-Fa-f]{2}$/.test(given) || parseInt(given, 16) !== xorChecksum(body)) {
    return { ok: false, error: 'checksum mismatch' };
  }

  const fields = body.split(',');
  if (fields[0] !== 'T' || fields.length !== 73) return { ok: false, error: 'not a telemetry line' };

  const n = fields.slice(1).map(Number);
  if (!n.every(Number.isFinite)) return { ok: false, error: 'bad number' };

  return {
    ok: true,
    seq: n[0],
    thermalOk: n[1] === 1,
    maxTemp: n[2],
    gpsFix: n[3] === 1,
    lat: n[4],
    lon: n[5],
    sats: n[6],
    uptime: n[7],
    grid: n.slice(8) // 64 temperatures, row by row
  };
}

if (typeof module !== 'undefined') module.exports = { xorChecksum, parseLine };
