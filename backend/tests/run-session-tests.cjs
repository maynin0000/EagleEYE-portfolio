// Run against the local Docker database without printing connection secrets.
require('dotenv').config();
const { spawnSync } = require('node:child_process');
const url = new URL(process.env.DATABASE_URL);
if (url.hostname === 'db') {
  url.hostname = '127.0.0.1';
  url.port = process.env.POSTGRES_PORT || '5432';
}
const result = spawnSync(process.execPath, ['--import', 'tsx', '--test', '--test-concurrency=1', 'tests/patrolSessions.test.ts', 'tests/patrolHistory.test.ts', 'tests/vehicleCommands.test.ts', 'tests/anomalyRegistration.test.ts', 'tests/anomalyQueries.test.ts', 'tests/anomalyDecisions.test.ts', 'tests/mock.test.ts', 'tests/realtime.test.ts', 'tests/mockLogicClient.test.ts'], {
  stdio: 'inherit', env: { ...process.env, DATABASE_URL: url.toString() }, timeout: 30000,
});
if (result.error) console.error(result.error.message);
process.exit(result.status ?? 1);
