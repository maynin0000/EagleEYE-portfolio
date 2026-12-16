const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');

const backend = path.resolve(__dirname, '..');
const compose = fs.readFileSync(path.join(backend, 'docker-compose.prod.yml'), 'utf8');
const nginx = fs.readFileSync(path.join(backend, 'docker/nginx/https.conf'), 'utf8');
const media = fs.readFileSync(path.join(backend, 'docker/mediamtx/mediamtx.yml'), 'utf8');
const envExample = fs.readFileSync(path.join(backend, '.env.production.example'), 'utf8');
const configureScript = fs.readFileSync(
  path.join(backend, 'docker/configure-media-production.sh'),
  'utf8',
);

assert.match(compose, /bluenviron\/mediamtx:1\.21\.0/);
assert.doesNotMatch(compose, /caddy:/);
assert.match(compose, /127\.0\.0\.1:9997:9997\/tcp/);
assert.match(compose, /127\.0\.0\.1:9998:9998\/tcp/);
assert.match(compose, /8189:8189\/udp/);
assert.match(
  compose,
  /MTX_AUTHINTERNALUSERS_0_IPS:\s+\$\{MEDIA_PUBLISH_IPS:\?required\}/,
);
assert.match(nginx, /location \^~ \/pv_001\//);
assert.match(nginx, /proxy_pass \$media/);
assert.match(media, /action: publish\s+path: pv_001/);
assert.match(media, /action: read\s+path: pv_001/);
assert.match(media, /ips: \[192\.0\.2\.1\/32\]/);
assert.match(envExample, /STREAM_URLS=PV_001=https:\/\/j15a205\.p\.ssafy\.io\/pv_001\/whep/);
assert.match(configureScript, /upsert_env STREAM_URLS/);
assert.doesNotMatch(configureScript, /cat >> .*env\.production/);
for (const protocol of ['rtsp', 'rtmp', 'hls', 'srt', 'moq', 'playback']) {
  assert.match(media, new RegExp(`^${protocol}: false$`, 'm'));
}

console.log('PASS existing EC2 Nginx + MediaMTX deployment configuration');
