// PJT16 Web Visualization - Node.js 로컬 웹 서버
// Firestore(commandData / sensingData) 를 읽어 REST API 로 제공하고, Vue + Chart.js 화면을 서빙한다.
//   node server.js                 -> Firestore 사용 (서비스 계정 키 필요)
//   node server.js --mock          -> 키 없이 가짜 데이터로 화면 확인
//   PJT16_FIREBASE_KEY=경로 node server.js / node server.js --key 경로
const path = require('path');
const fs = require('fs');
const express = require('express');

const args = process.argv.slice(2);
const MOCK = args.includes('--mock');
const PORT = Number(process.env.PORT || argValue('--port') || 3000);
const COL_COMMAND = 'commandData';
const COL_SENSING = 'sensingData';

function argValue(name) {
  const i = args.indexOf(name);
  return i >= 0 ? args[i + 1] : undefined;
}

function findKey() {
  const cands = [argValue('--key'), process.env.PJT16_FIREBASE_KEY,
    path.join(__dirname, '..', 'ssafy_embedded.json'),
    path.join(__dirname, '..', 'firebase_key.json')];
  return cands.find((p) => p && fs.existsSync(p));
}

// ---------------------------------------------------------------- data source
let source;
if (MOCK) {
  source = mockSource();
  console.log('[web] MOCK 모드: 가짜 데이터 사용');
} else {
  const keyPath = findKey();
  if (!keyPath) {
    console.error('[web] 서비스 계정 키가 없습니다. ../ssafy_embedded.json 에 두거나 --key 로 지정하세요. (화면만 보려면 --mock)');
    process.exit(1);
  }
  const { initializeApp, cert } = require('firebase-admin/app');
  const { getFirestore } = require('firebase-admin/firestore');
  const key = JSON.parse(fs.readFileSync(keyPath, 'utf8'));
  initializeApp({ credential: cert(key) });
  const db = getFirestore();
  console.log(`[web] Firestore 프로젝트: ${key.project_id}`);
  source = {
    project: key.project_id,
    async latest(col, limit) {
      // 문서 ID 가 'YYYY-mm-dd HH:MM:SS.mmm' 이므로 time 필드 내림차순 = 최신순
      const snap = await db.collection(col).orderBy('time', 'desc').limit(limit).get();
      return snap.docs.map((d) => d.data());
    },
  };
}

function mockSource() {
  const cmds = ['go', 'back', 'left', 'right', 'stop', 'mode_manual', 'mode_auto'];
  const pad = (n, w = 2) => String(n).padStart(w, '0');
  const fmt = (d) => `${d.getFullYear()}-${pad(d.getMonth() + 1)}-${pad(d.getDate())} ` +
    `${pad(d.getHours())}:${pad(d.getMinutes())}:${pad(d.getSeconds())}.${pad(d.getMilliseconds(), 3)}`;
  return {
    project: 'mock',
    async latest(col, limit) {
      const now = Date.now();
      return Array.from({ length: limit }, (_, i) => {
        const t = fmt(new Date(now - i * 5000));
        if (col === COL_SENSING) {
          return { time: t, num1: +(44 + 4 * Math.sin((now / 5000 - i) / 4)).toFixed(1),
            num2: +(-60 + 8 * Math.cos((now / 5000 - i) / 3)).toFixed(1),
            cpu_temp: +(44 + 4 * Math.sin((now / 5000 - i) / 4)).toFixed(1), gpu_temp: +(42 + 3 * Math.sin((now / 5000 - i) / 4)).toFixed(1),
            wifi_dbm: +(-60 + 8 * Math.cos((now / 5000 - i) / 3)).toFixed(1), wifi_link: 60, cpu_load: 25, mem_used: 48,
            battery_v: +(11.4 - i * 0.002).toFixed(2), is_finish: 1,
            manual_mode: i % 20 < 15 ? 1 : 0, last_cmd: cmds[i % 5] };
        }
        return { time: t, cmd_string: cmds[(i * 3) % cmds.length], is_finish: 0, arg_string: 'speed=0.40;duration=1.0' };
      });
    },
  };
}

// ---------------------------------------------------------------- web server
const app = express();
app.use(express.static(path.join(__dirname, 'public')));
app.use('/vendor/vue', express.static(path.join(__dirname, 'node_modules/vue/dist')));
app.use('/vendor/chart', express.static(path.join(__dirname, 'node_modules/chart.js/dist')));

const clamp = (v, lo, hi, def) => Math.min(hi, Math.max(lo, Number(v) || def));

app.get('/api/sensing', async (req, res) => {
  try { res.json(await source.latest(COL_SENSING, clamp(req.query.limit, 1, 500, 60))); }
  catch (e) { res.status(500).json({ error: String(e.message || e) }); }
});

app.get('/api/commands', async (req, res) => {
  try { res.json(await source.latest(COL_COMMAND, clamp(req.query.limit, 1, 500, 100))); }
  catch (e) { res.status(500).json({ error: String(e.message || e) }); }
});

app.get('/api/info', (req, res) => res.json({ project: source.project, mock: MOCK }));

app.listen(PORT, () => console.log(`[web] http://localhost:${PORT}`));
