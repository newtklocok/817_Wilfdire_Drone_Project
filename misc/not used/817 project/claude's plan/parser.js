/*
  parser.js - turns the text lines coming from the radio into JS objects.
  Used by groundstation.html (keep both files in the same folder).

  Line format:   <body>*<XX>     XX = XOR of every character of <body>, as 2 hex digits
  Telemetry:     T,seq,threshold,alert,maxTemp,thermalOk,gpsFix,lat,lon,sats,uptime,grid
*/

function xorChecksum(text) {
  let c = 0;
  for (let i = 0; i < text.length; i++) c ^= text.charCodeAt(i);
  return c;
}

function addChecksum(body) {
  return body + '*' + xorChecksum(body).toString(16).toUpperCase().padStart(2, '0');
}

// One received line -> object. Always has ok: true/false (and error: "..." when false).
function parseLine(raw) {
  const line = raw.trim();
  const star = line.lastIndexOf('*');
  if (star < 0) return { ok: false, error: 'no checksum' };

  const body = line.slice(0, star);
  const given = line.slice(star + 1);
  if (!/^[0-9A-Fa-f]{2}$/.test(given)) return { ok: false, error: 'bad checksum field' };
  if (parseInt(given, 16) !== xorChecksum(body)) return { ok: false, error: 'checksum mismatch' };

  const f = body.split(',');
  if (f[0] !== 'T') return { ok: false, error: 'unknown line type "' + f[0] + '"' };
  if (f.length !== 12) return { ok: false, error: 'telemetry: expected 12 fields, got ' + f.length };
  if (!/^[0-9A-Fa-f]{128}$/.test(f[11])) return { ok: false, error: 'telemetry: bad thermal grid' };

  const grid = [];                                    // 64 temperatures in deg C, row by row
  for (let i = 0; i < 64; i++) grid.push(parseInt(f[11].substr(i * 2, 2), 16) / 2);

  return {
    ok: true,
    seq:       parseInt(f[1], 10),
    threshold: parseFloat(f[2]),
    alert:     f[3] === '1',
    maxTemp:   parseFloat(f[4]),
    thermalOk: f[5] === '1',
    gpsFix:    f[6] === '1',
    lat:       parseFloat(f[7]),
    lon:       parseFloat(f[8]),
    sats:      parseInt(f[9], 10),
    uptime:    parseInt(f[10], 10),                   // seconds
    grid:      grid
  };
}

// Command for the drone:  C,threshold*XX\n
function buildCommand(threshold) {
  return addChecksum('C,' + Number(threshold).toFixed(1)) + '\n';
}

if (typeof module !== 'undefined') module.exports = { xorChecksum, addChecksum, parseLine, buildCommand };
