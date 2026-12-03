function xorChecksum(text) {
  let result = 0;
  for (let i = 0; i < text.length; i++) result ^= text.charCodeAt(i);
  return result;
}

function buildCommand(threshold) {
  const body = 'C,' + threshold.toFixed(1);
  const checksum = xorChecksum(body).toString(16).toUpperCase().padStart(2, '0');
  return body + '*' + checksum + '\n';
}

// T,seq,threshold,alert,maxTemp,gpsFix,lat,lon,sats,uptime,thermalOk,grid
function parseLine(raw) {
  const line = raw.trim();
  const star = line.lastIndexOf('*');
  if (star < 0) return { error: 'Missing checksum' };

  const body = line.slice(0, star);
  const given = line.slice(star + 1);
  if (!/^[0-9a-f]{2}$/i.test(given) || parseInt(given, 16) !== xorChecksum(body)) {
    return { error: 'Bad checksum' };
  }

  const fields = body.split(',');
  if (fields.length !== 12 || fields[0] !== 'T') {
    return { error: 'Unexpected packet format' };
  }

  const [, seq, threshold, alert, maxTemp, gpsFix, lat, lon, sats, uptime, thermalOk, grid] = fields;
  if (![seq, sats, uptime].every(value => /^\d+$/.test(value)) ||
      ![alert, gpsFix, thermalOk].every(value => /^[01]$/.test(value)) ||
      ![threshold, maxTemp, lat, lon].every(value => /^-?\d+(\.\d+)?$/.test(value)) ||
      !/^[0-9a-f]{128}$/i.test(grid)) {
    return { error: 'Invalid telemetry fields' };
  }

  return {
    seq: Number(seq),
    threshold: Number(threshold),
    alert: alert === '1',
    maxTemp: Number(maxTemp),
    gpsFix: gpsFix === '1',
    lat: Number(lat),
    lon: Number(lon),
    sats: Number(sats),
    uptime: Number(uptime),
    thermalOk: thermalOk === '1',
    grid: Array.from({ length: 64 }, (_, i) => parseInt(grid.slice(i * 2, i * 2 + 2), 16) / 2)
  };
}

if (typeof module !== 'undefined') {
  module.exports = { xorChecksum, parseLine, buildCommand };
}