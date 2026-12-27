// Browser and Node share the decoder. No network or local server is required.
(() => {
  'use strict';
  const axes = (id, label) => ['ax','ay','az','gx','gy','gz'].map(axis =>
    [id + '.' + axis, label + ' ' + axis, 'LSB', 1]);
  const sensors = [
    [],
    [['tsd20','TSD20 距離','mm',1]],
    [['mb1240','MB1240 距離','mm',1]],
    [['dps310.pressure','DPS310 気圧','hPa',1/10000], ['dps310.temp','DPS310 温度','°C',1/100]],
    [['as5600','AS5600 角度','°',360/4096]],
    axes('mpu6050','MPU-6050'),
    axes('icm45688p','ICM-45688-P'),
  ];
  const descriptors = new Map(sensors.flat().map(d => [d[0], d]));
  const aliases = new Map([['距離','tsd20'],['TSD20','tsd20'],['気圧','pressure'],
    ['チップ温度','temp'],['BOOT','boot'],['D0','d0'],['D1','d1'],['D2','d2']]);
  const numeric = status => status === 0 || status === 1 || status === 6;

  function logBuilder(isDemo) {
    const channels = new Map(), sync = [], warnings = [];
    let utcOffsetUs = null;
    function channel(id, name, unit) {
      let c = channels.get(id);
      if (!c) {
        c = {id, name, unit, samples: []};
        channels.set(id, c);
      } else if (unit !== c.unit) {
        throw Error(name + ' の単位が途中で変化している。');
      }
      return c;
    }
    function finish(allowSyncOnly=false) {
      if (!channels.size && !(allowSyncOnly && sync.length)) throw Error('表示できるセンサーの記録がない。');
      for (const c of channels.values()) {
        if (c.samples.some((s,i,a) => i && a[i-1].us > s.us)) {
          c.samples.sort((a,b) => a.us - b.us);
          warnings.push(c.name + ' の記録を取得時刻順に並べ替えた。');
        }
      }
      for (const anchor of sync) {
        if (anchor.utcUs === null) continue;
        const offset = anchor.utcUs - anchor.us;
        if (utcOffsetUs === null) utcOffsetUs = offset;
        else if (Math.abs(utcOffsetUs - offset) > 1000) {
          warnings.push('同期点のずれが1 msを超えている。日時は最初の同期点からの概算。');
          break;
        }
      }
      return {channels: [...channels.values()], utcOffsetUs, sync, isDemo, warnings};
    }
    return {channel, sync, warnings, finish};
  }

  function binary(bytes, isDemo, live=false) {
    const log = logBuilder(isDemo);
    const d = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const tail = (d.byteLength - 8) % 40;
    if (tail) log.warnings.push('末尾の未完レコード（' + tail + 'バイト）を除いて表示。');
    const groups = [];
    for (let p = 8; p + 40 <= d.byteLength; p += 40) {
      const us = Number(d.getBigUint64(p, true)), seq = d.getUint32(p+8, true);
      const id = d.getUint8(p+12), status = d.getUint8(p+13), clock = d.getUint8(p+14);
      if (!Number.isSafeInteger(us) || id < 1 || id > 7 || status > 7 ||
          clock > 2 || d.getUint8(p+15) !== 0) {
        throw Error('ログのレコードが不正（位置 ' + p + ' バイト）。');
      }
      const used = id === 7 ? 2 : sensors[id].length;
      for (let j = used; j < 6; j++) {
        if (d.getInt32(p+16+j*4,true) !== 0) throw Error('未使用フィールドが非ゼロ（位置 ' + p + ' バイト）。');
      }
      if (id === 4 && d.getUint32(p+16, true) >= 4096) throw Error('AS5600の生値が12ビット範囲外。');
      if (id === 7) {
        const utcUs = Number(d.getBigInt64(p+16, true));
        if (!Number.isSafeInteger(utcUs)) throw Error('同期時刻が表現可能範囲を超えている。');
        log.sync.push({seq, us, utcUs: status === 0 && utcUs !== 0 ? utcUs : null});
        continue;
      }
      const group = groups[id] ??= sensors[id].map(([key, name, unit]) => log.channel(key, name, unit));
      for (let j = 0; j < group.length; j++) {
        const raw = d.getInt32(p+16+j*4, true);
        const value = numeric(status) ? raw * sensors[id][j][3] : null;
        group[j].samples.push({us, seq, raw, value, status, clock});
      }
    }
    return log.finish(live);
  }

  // The monitor writes one observation per line. Accept quoted fields, including commas.
  function fields(line) {
    if (!line.includes('"')) return line.split(',');
    const out = [];
    let field = '', quoted = false;
    for (let i = 0; i < line.length; i++) {
      const ch = line[i];
      if (ch === '"') {
        if (quoted && line[i+1] === '"') { field += '"'; i++; }
        else quoted = !quoted;
      } else if (ch === ',' && !quoted) {
        out.push(field); field = '';
      } else field += ch;
    }
    if (quoted) throw Error('CSVの引用符が閉じていない。');
    out.push(field);
    return out;
  }

  function csv(text) {
    let lines = text.trim().split(/\r?\n/);
    // An S27 USB recording also carries the boot banner and status messages.
    const usbHeader = lines.indexOf('seq,time_us,raw_mm,status');
    if (usbHeader >= 0) {
      lines = lines.slice(usbHeader).filter(line =>
        !/^\[(status|latest|sd|sync|stop)\] /.test(line));
    }
    const header = fields(lines[0]).map(x => x.trim());
    const col = key => header.indexOf(key);
    const t = col('time_us'), n = col('seq'), st = col('status'), chan = col('channel');
    const mm = col('raw_mm'), r = col('raw'), v = col('value'), source = col('source');
    const unit = col('unit'), name = col('name'), utc = col('utc_us');
    const pc = col('pc_received_at'), unix = col('pc_received_unix_us');
    const clock = col('time_source'), packet = col('packet_seq'), sd = col('sd_recording');
    if (t < 0 || n < 0 || st < 0 || (mm < 0 && (chan < 0 || (r < 0 && v < 0)))) {
      throw Error('S27ログまたは対応CSVを選択する。CSVには time_us, seq, status と測定値が必要。');
    }
    const log = logBuilder(false);
    const version = col('viewer_version');
    let simulated = false, viewerVersion;
    for (let i = 1; i < lines.length; i++) {
      if (!lines[i].trim()) continue;
      const f = fields(lines[i]);
      if (version >= 0 && viewerVersion === undefined) viewerVersion = f[version]?.trim();
      const num = k => f[k]?.trim() ? Number(f[k]) : NaN;
      const us = num(t), seq = num(n), status = num(st);
      const key = mm >= 0 ? 'tsd20' : f[chan]?.trim();
      const id = aliases.get(key) ?? key;
      const desc = descriptors.get(id);
      const raw = num(mm >= 0 ? mm : r >= 0 ? r : v);
      const value = !numeric(status) ? null :
        Number.isFinite(num(v)) ? num(v) : raw * (desc?.[3] ?? 1);
      if (!id || !Number.isSafeInteger(us) || us < 0 || !Number.isInteger(seq) ||
          seq < 0 || seq > 0xffffffff || !Number.isInteger(status) || status < 0 || status > 7 ||
          (numeric(status) && (!Number.isFinite(raw) || !Number.isFinite(value)))) {
        throw Error('CSV ' + (i+1) + ' 行目の時刻・連番・状態・値を確認する。');
      }
      simulated ||= /mock|demo|模擬|デモ/i.test(f[source] ?? '') || status === 6;
      const meta=pc>=0 ? {received:f[pc],unix:f[unix],clock:f[clock],packet:f[packet],sd:f[sd],source:f[source]} : {};
      if(id==='sync'){
        log.sync.push({seq,us,utcUs:status===0 && num(utc)>0?num(utc):null,...meta});
        continue;
      }
      if (!log.sync.length && Number.isSafeInteger(num(utc)) && num(utc) > 0)
        log.sync.push({seq, us, utcUs: num(utc), inferred:true});
      const c = log.channel(id, f[name] || desc?.[1] || key, f[unit] ?? desc?.[2] ?? '');
      c.samples.push({us, seq, raw: Number.isFinite(raw) ? raw : 0, value, status,...meta});
    }
    const data = log.finish();
    data.isDemo = simulated;
    if (viewerVersion && /^v[0-9]+(?:\.[0-9]+){1,3}$/.test(viewerVersion) && viewerVersion.length <= 32)
      data.viewerVersion = viewerVersion;
    return data;
  }

  function parse(input, filename = '') {
    const bytes = input instanceof Uint8Array ? input : new Uint8Array(input);
    const magic = new TextDecoder().decode(bytes.subarray(0, 8));
    if (magic === 'S27LOG01' || magic === 'S27DEMO1') return binary(bytes, magic === 'S27DEMO1');
    if (/\.s27$/i.test(filename) || bytes.subarray(0, 256).includes(0))
      throw Error('S27ログのヘッダーを確認できない。');
    return csv(new TextDecoder('utf-8', {fatal: true}).decode(bytes));
  }

  function demo() {
    // A short, deterministic 15-second example. No samples are taken from the host.
    const log = logBuilder(true);
    log.sync.push({seq: 0, us: 0, utcUs: Date.UTC(2026,11,25,0,0,0)*1000});
    const rates = [0,200,10,8,200,100,200];
    for (let id = 1; id <= 6; id++) {
      const group = sensors[id].map(([key, name, unit]) => log.channel(key, name, unit));
      for (let seq = 0; seq < rates[id]*15; seq++) {
        const t = seq / rates[id], us = Math.round(t * 1e6);
        const altitude = 3500 + 130*Math.sin(2.6*t) + 60*Math.cos(5*t);
        const phase = seq % 1000;
        const status = id !== 1 ? 0 : phase >= 905 && phase < 945 ? 2 : phase === 100 ? 1 : 0;
        let values;
        if (id === 1) values = [status === 2 ? 0 : status === 1 ? 50000 :
          phase >= 405 && phase < 620 ? 20000 : phase === 325 ? 8300 : altitude+15*Math.sin(seq)];
        else if (id === 2) values = [10 * Math.round((altitude + 25*Math.cos(seq))/10)];
        else if (id === 3) values = [10128500 + 300*Math.sin(t), 2150+12*Math.cos(t/4)];
        else if (id === 4) values = [85 + 27*Math.sin(2.6*t)];
        else values = [680*Math.sin(t),195*Math.cos(3*t),16000+350*Math.sin(t*3),
          65*Math.cos(t),213*Math.sin(t),135*Math.sin(2*t)];
        group.forEach((c, j) => {
          const raw = Math.round(values[j]);
          c.samples.push({us, seq, raw, value: numeric(status) ? raw*sensors[id][j][3] : null, status});
        });
      }
    }
    return log.finish();
  }

  function packet(bytes) {
    if(bytes.length<52||bytes[0]!==83||bytes[1]!==50||bytes[2]!==55||bytes[3]!==33||
        bytes[4]>3||bytes[5]>30||bytes.length!==12+40*bytes[5])throw Error('USB フレーム形式エラー');
    // The bridge has already checked the checksum. Skip 4 bytes so the remaining
    // envelope takes exactly the same space as the eight-byte file header.
    return binary(bytes.subarray(4),!!(bytes[4]&1),true);
  }
  globalThis.SensorLog = {parse, demo, packet};
})();
