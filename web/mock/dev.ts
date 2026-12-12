// `npm run dev:mock`: fake daemon on :5801 + Vite dev server on :5173 proxying /api to it.
import { createServer } from 'vite';
import { startMockServer } from './server';

const apiPort = Number(process.env.MOCK_PORT ?? 5801);
const mock = await startMockServer({ port: apiPort, root: process.argv.includes('--root') });
process.env.ORION_API = `http://127.0.0.1:${mock.port}`;
const vite = await createServer({ configFile: new URL('../vite.config.ts', import.meta.url).pathname });
await vite.listen();
vite.printUrls();
console.log(`mock oriond API on http://127.0.0.1:${mock.port}  (GET /mock/offline?ms=6000 simulates an outage, GET /mock/fms?attached=1|0|null the robot's field-connection report, GET /mock/npu?mode=ok|unavailable|error&mock=0|1 the object-detection scenario)`);
