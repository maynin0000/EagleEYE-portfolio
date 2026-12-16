import 'dotenv/config';
import { createInterface } from 'node:readline';
import { MockLogicClient } from './mockLogicClient';

if (process.env.NODE_ENV === 'production') throw new Error('Mock 클라이언트는 개발 환경에서 실행하세요.');
const token = process.env.INTERNAL_TOKEN;
if (!token) throw new Error('백엔드와 같은 INTERNAL_TOKEN을 설정하세요.');
const client = new MockLogicClient({ url: process.env.MOCK_BACKEND_URL ?? 'http://localhost:3000',
  token, vehicleCode: process.env.MOCK_VEHICLE_CODE ?? 'PV_001', log: console.log });
const input = createInterface({ input: process.stdin, output: process.stdout });
console.log('Mock 로직 서버: confirm(사건 확정), lost(대상 상실), fail(다음 명령 실패), reconnect, quit');
input.on('line', line => {
  switch (line.trim()) {
    case 'confirm': void client.confirm().catch(error => console.error(String(error))); break;
    case 'lost': client.loseTarget(); break;
    case 'fail': client.failNext(); break;
    case 'reconnect': client.reconnect(); break;
    case 'quit': shutdown(); break;
    default: console.log('confirm / lost / fail / reconnect / quit');
  }
});
function shutdown() { client.stop(); input.close(); }
process.on('SIGINT', shutdown);
process.on('SIGTERM', shutdown);
client.start();
