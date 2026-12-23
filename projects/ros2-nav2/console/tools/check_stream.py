"""Isolated loopback stream test. Mock only, no command requests."""
import asyncio
import sys
import json
from pathlib import Path
from aiohttp.test_utils import TestClient, TestServer
from aiohttp import WSMsgType

root = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(root))
import server


async def run():
    config = server.DEFAULT_CONFIG
    state = server.StateStore(config)
    mock = server.MockSource(state)
    manager = server.ProcessManager(state, config, mock=True)
    app = server.create_app(config, state, manager, None, mock, root/'web')
    mock.start()
    try:
        async with TestClient(TestServer(app, host='127.0.0.1')) as client:
            assert (await client.get('/')).status == 200
            assert 'freshScan' in await (await client.get('/app.js')).text()
            ws = await client.ws_connect('/ws')
            seen = set()
            for _ in range(60):
                m = await ws.receive(timeout=2)
                if m.type == WSMsgType.BINARY:
                    assert m.data.startswith(b'EVM1')
                    seen.add('map')
                elif m.type == WSMsgType.TEXT:
                    d = json.loads(m.data)
                    if d['type'] == 'scene' and d['scan'] and d['scan_transformed']:
                        seen.add('scan')
                    if d['type'] == 'telemetry' and d['ros_connected']:
                        age = d['pose']['age_ms']
                        if age is not None and age < 1500:
                            seen.add('pose')
                if len(seen) == 3:
                    break
            await ws.close()
            assert len(seen) == 3, seen
            print('Loopback mock PASS', sorted(seen))
    finally:
        mock.stop()


asyncio.run(run())
