// Parse and verify a single ASCII radio message. Return null for corrupted data.
function parsePacket(line) {
  line = line.trim();
  const match = line.match(/^(@[BTGE],[^*]*)\*([0-9a-fA-F]{2})$/);
  if (!match) return null;
  let checksum = 0;
  for (const c of match[1]) checksum ^= c.charCodeAt(0);
  if (checksum !== parseInt(match[2], 16)) return null;
  const p = match[1].split(',');
  if (!/^\d+$/.test(p[1])) return null;
  const id = Number(p[1]);
  if (!Number.isSafeInteger(id)) return null;
  if (p[0] === '@B' && p.length === 3 && /^[A-Za-z0-9+/]{171}=$/.test(p[2])) {
    try {
      const raw = typeof atob === 'function' ? atob(p[2]) : Buffer.from(p[2], 'base64').toString('binary');
      if (raw.length !== 128) return null;
      const values = [];
      for (let i=0; i<64; i++) {
        let n=raw.charCodeAt(2*i) | (raw.charCodeAt(2*i+1)<<8);
        if (n >= 32768) n -= 65536;
        if (n < -400 || n > 1250) return null;
        values.push(n / 10);
      }
      return {type:'B', id, values};
    } catch { return null; }
  }
  if (p[0] === '@T' && p.length === 11 && /^[0-7]$/.test(p[2]) && p.slice(3).every(x => /^-?\d+$/.test(x) && Number(x) >= -400 && Number(x) <= 1250))
    return {type:'T', id, row:Number(p[2]), values:p.slice(3).map(x=>Number(x)/10)};
  if (p[0] === '@E' && p.length === 3 && p[2] === 'THERMAL') return {type:'E',id};
  if (p[0] === '@G' && p.length === 6 && ['0','1'].includes(p[2])) {
    let sat = /^\d+$/.test(p[5]) ? Number(p[5]) : null;
    if (p[2] === '0' && p[3] === '' && p[4] === '') return {type:'G',id,valid:false,sat};
    if (p[2] === '1' && p[3] !== '' && p[4] !== '') {
      let lat=Number(p[3]), lon=Number(p[4]);
      if (Number.isFinite(lat) && Number.isFinite(lon) && Math.abs(lat)<=90 && Math.abs(lon)<=180) return {type:'G',id,valid:true,lat,lon,sat};
    }
  }
  return null;
}
if (typeof module !== 'undefined') module.exports={parsePacket};
