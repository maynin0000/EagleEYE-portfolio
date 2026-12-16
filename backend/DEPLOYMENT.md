# EC2 첫 배포 안내 — Story 167

대상 서버: `j15a205.p.ssafy.io`, Ubuntu 24.04, 로그인 사용자 `ubuntu`.
이 문서는 **백엔드 배포** 절차다. 프론트 페이지·영상·Jenkins는 별도 작업이다.

## 어디에서 무엇을 하나요?

| 장소 | 할 일 |
|---|---|
| 내 PC의 브라우저 | GitLab MR 확인, 배포 후 HTTPS 주소 확인, Postman |
| MobaXterm의 EagleEYE(ubuntu) 탭 | 아래 Ubuntu 명령 실행. EC2를 조종하는 리모컨이라고 생각하면 된다 |
| 로컬 프로젝트 터미널 | Mock 실행. EC2 터미널과 혼동하지 않는다 |

아래 명령은 별도 표시가 없으면 **MobaXterm EC2 터미널**에 입력한다. 명령 앞의 `ubuntu@...:~$`는 복사하지 않는다. 한 블록을 실행하고 결과를 확인한 다음으로 넘어간다. 실패했으면 다음 블록을 연달아 실행하지 않는다.

## 1. 코드가 GitLab에 올라왔는지 확인

작업 브랜치: `chore/S15P21A205-167-ec2-deployment`.
일반 배포는 MR 검토·develop 병합 후 진행한다. MR 전에 첫 배포를 검증하려면 아래의 작업 브랜치 선택 명령을 사용한다. Compose 공통 설정이므로 자동 머지 별칭 `git mrp`는 사용하지 않는다.

EC2 접속 후 확인:

```bash
hostname
docker --version
docker compose version
docker ps
sudo ufw status
sudo ss -lntp
```

`docker ps`가 권한 오류 없이 표를 보여야 한다. UFW는 `active`여야 한다. 80/443을 이미 다른 프로그램이 사용하면 여기서 멈추고 어떤 프로그램인지 확인한다. 기존 프로그램을 임의로 끄지 않는다.

## 2. 저장소 위치 확인

이미 `/srv/eagleeye/app`에 clone했다면 다시 clone하지 않는다.

```bash
cd /srv/eagleeye/app
git status --short
git branch --show-current
```

폴더가 없고 아직 clone하지 않았다면 다음을 한 번 실행한다.

```bash
sudo mkdir -p /srv/eagleeye
sudo chown ubuntu:ubuntu /srv/eagleeye
cd /srv/eagleeye
git -c credential.helper= clone https://lab.ssafy.com/s15-mobility-autodriving-sub1/S15P21A205.git app
cd app
```

Username에는 Deploy Token의 사용자 이름, Password에는 토큰을 입력한다. 비밀번호 입력 중 글자가 안 보여도 정상이다. 토큰을 URL에 붙이지 않는다. 이 방식은 토큰을 저장하지 않아 다음 fetch 때 다시 물을 수 있다. `read_repository` 권한이면 내려받기에 충분하다.

`git status --short`에 수정 파일이 나오면 덮어쓰기 명령을 실행하지 말고 변경부터 확인한다.

병합 후 일반 배포:

```bash
git -c credential.helper= fetch origin
git switch develop
git merge --ff-only origin/develop
```

아직 병합 전이고 **167번을 검증할 경우에만**, 위의 switch/merge 대신:

```bash
git -c credential.helper= fetch origin
git switch --track origin/chore/S15P21A205-167-ec2-deployment
```

이미 그 브랜치가 있다면 `git switch chore/S15P21A205-167-ec2-deployment` 후 `git merge --ff-only origin/chore/S15P21A205-167-ec2-deployment`를 사용한다.

```bash
cd /srv/eagleeye/app/backend
ls docker-compose.prod.yml
```

파일이 보여야 한다. 없으면 다른 브랜치 또는 오래된 코드다.

## 3. 서버 전용 비밀 설정 만들기

```bash
bash docker/setup-production.sh
ls -l .env.production
```

스크립트가 DB 비밀번호, 로그인 토큰 서명키, 로직 서버 토큰을 각각 무작위로 만든다. `.env.production`은 실제 비밀 금고이며 Git에 올리지 않는다. `-rw-------`이면 소유자만 읽고 쓸 수 있다. 이미 파일이 있으면 덮어쓰지 않고 중단하므로 정상이다. 파일 내용을 채팅이나 스크린샷으로 공유하지 않는다.

**기존 DB가 생긴 뒤 이 파일을 지우고 다시 만들면 안 된다.** DB 안의 비밀번호와 새 파일의 비밀번호가 달라져 접속이 실패할 수 있다.

`.env.production.example`은 항목 설명용이다. 직접 수정할 때는 `nano .env.production`을 사용하고 Ctrl+O → Enter → Ctrl+X로 저장한다. DB 비밀번호는 URL에 넣기 안전한 hex 값을 유지한다.

## 4. 긴 명령을 줄이는 별명 만들기

```bash
dc() { docker compose --env-file .env.production -f docker-compose.prod.yml "$@"; }
dc config --quiet
```

`dc`는 긴 Compose 명령을 줄인 이름이다. 오류 없이 끝나면 기본 설정 문법이 맞다. `--quiet` 없이 config를 출력하면 비밀값까지 보일 수 있다.

MobaXterm에 **다시 접속할 때마다** 다음 두 줄을 다시 실행한다.

```bash
cd /srv/eagleeye/app/backend
dc() { docker compose --env-file .env.production -f docker-compose.prod.yml "$@"; }
```

## 5. DB와 API 먼저 실행

```bash
dc up -d --build --wait db api
dc ps
dc exec -T api curl -fsS http://127.0.0.1:3000/health
dc exec -T api curl -fsS http://127.0.0.1:3000/health/db
```

첫 빌드는 인터넷에서 이미지를 받아 몇 분 걸릴 수 있다. 두 서비스가 healthy이고 health 요청이 성공해야 한다. `3000`은 API 컨테이너 안의 주소여서 `dc exec`로 들어가 검사한다. EC2 호스트의 `localhost:3000`은 열지 않았다.

오류 시:

```bash
dc logs --tail=80 api db
```

새 DB에는 6개 테이블과 PV_001, 루트 A~E만 생긴다. operator01/operator02는 생기지 않는다. 초기 SQL은 빈 볼륨에서만 실행된다. 기존 개발 DB를 운영 볼륨으로 재사용하지 않는다.

## 6. 실제 사용할 관제 계정 만들기

```bash
bash docker/create-operator.sh
```

화면에 나오는 질문에 차례로 로그인 ID, 표시 이름, 비밀번호를 입력한다. 비밀번호는 16자 이상이며 UTF-8 기준 72바이트 이하다. 입력 중 화면에 표시되지 않는다. 비밀번호 관리 도구에 보관한다.

이 계정은 현재 API를 사용하는 관제 계정이다. 별도의 ADMIN/VIEWER 역할이나 한 명만 제어하는 기능이 추가되는 것은 아니다. 같은 로그인 ID로 다시 실행해도 기존 비밀번호를 바꾸지 않는다.

## 7. HTTPS 인증서를 처음 발급받기

인증서는 브라우저가 “정말 우리 서버인가?”를 확인하는 신분증이다. 발급기관이 도메인의 80번 포트에 접속해서 소유 여부를 확인한다.

```bash
getent ahostsv4 j15a205.p.ssafy.io
sudo ufw allow 80/tcp
sudo ufw allow 443/tcp
sudo ufw status
dc --profile bootstrap up -d acme
```

UFW의 22번 허용은 유지한다. DNS가 제공받은 EC2를 가리키고 외부에서도 80번에 도달해야 한다. SSAFY의 클라우드 방화벽이 차단하면 UFW만 열어도 해결되지 않으므로 담당자에게 확인한다.

인증서 만료 알림을 받을 이메일을 입력한다. 약관은 https://letsencrypt.org/repository/ 에서 확인한다. 아래 `--agree-tos`는 사용자가 해당 약관에 동의하여 실행하는 옵션이다.

```bash
read -r -p '인증서 알림을 받을 이메일: ' CERT_EMAIL
dc run --rm --no-deps certbot certonly --webroot -w /var/www/certbot \
  --cert-name j15a205.p.ssafy.io -d j15a205.p.ssafy.io \
  --email "$CERT_EMAIL" --agree-tos --non-interactive
unset CERT_EMAIL
```

성공하면 인증서 저장 위치와 만료 날짜가 나온다. 실패하면 다음 단계로 넘어가지 않는다. 80번 외부 접속, DNS, 발급 제한 메시지를 확인한다. 실패를 반복하면 발급 제한에 걸릴 수 있다. 자체 서명 인증서를 실제 서비스의 대체 인증서로 사용하지 않는다.

## 8. HTTPS 서비스 열기

```bash
dc stop acme
dc up -d nginx
dc exec -T nginx nginx -t
dc ps
curl -fsS https://j15a205.p.ssafy.io/health
curl -fsS https://j15a205.p.ssafy.io/health/db
```

이제 **내 PC의 브라우저**에서 `https://j15a205.p.ssafy.io/health`를 연다. 인증서 경고 없이 JSON 응답이 보이면 외부 HTTPS 연결이 된 것이다. `/`에서 404가 나오는 것은 프론트가 아직 없기 때문일 수 있다. 지금은 화면 사이트가 아닌 API를 배포했다.

내 PC의 Postman에서 base_url을 `https://j15a205.p.ssafy.io`로 바꾸고, 방금 만든 계정으로 로그인·차량·루트를 조회한다. 토큰이 들어 있는 Postman 환경을 export해서 공유하지 않는다. 개발용 Collection의 Mock 폴더는 운영에서 404가 정상이다.

DB 5432/API 3000/Jenkins 8989는 이번에 열지 않는다. Docker 공개 포트는 UFW를 우회할 수 있으므로 Compose에서도 nginx의 80/443만 공개한다. 근거: [Docker 포트 공개 문서](https://docs.docker.com/engine/network/port-publishing/).

## 9. 인증서 자동 갱신 등록

배포 경로가 정확히 `/srv/eagleeye/app/backend`일 때:

```bash
sudo install -m 644 docker/eagleeye-cert-renew.service /etc/systemd/system/eagleeye-cert-renew.service
sudo install -m 644 docker/eagleeye-cert-renew.timer /etc/systemd/system/eagleeye-cert-renew.timer
sudo systemctl daemon-reload
sudo systemctl enable --now eagleeye-cert-renew.timer
sudo systemctl list-timers eagleeye-cert-renew.timer
bash docker/renew-certificate.sh --dry-run
```

마지막 명령은 시험 갱신이다. 인증서 갱신에 성공하고 Nginx 설정 검사·reload가 성공해야 한다. 타이머는 하루 두 번 확인하며 갱신 필요 시 인증서를 바꾼다. 80번의 인증 경로를 계속 유지한다. 경로를 바꿔 설치했다면 service의 두 경로도 실제 위치에 맞춰야 한다.

문제 확인: `sudo journalctl -u eagleeye-cert-renew.service --no-pager -n 50`.

## 9.1 기존 EC2에 MediaMTX 연결

MediaMTX는 새 EC2나 새 TLS 프록시를 만들지 않는다. 현재 운영 중인
`j15a205.p.ssafy.io`의 Nginx와 인증서를 그대로 사용한다. Nginx가
`/pv_001/*` WHIP/WHEP 신호 요청을 MediaMTX로 전달하고, 실제 WebRTC 미디어는
EC2의 8189 UDP/TCP로 직접 연결된다.

기존 `.env.production`을 삭제하거나 `setup-production.sh`로 다시 만들지 않는다.
영상 송출 PC에서 확인한 공인 IP/CIDR을 다음 스크립트에 전달한다. 스크립트는
기존 DB/JWT 비밀값을 보존하고 MediaMTX 항목만 추가·갱신하며 새 비밀번호를
출력하지 않는다.

```bash
cd /srv/eagleeye/app/backend
bash docker/configure-media-production.sh ROS_PC_PUBLIC_IP/32
```

영상 송출 PC의 공인 IP가 바뀌면 같은 스크립트를 새 CIDR로 다시 실행한다.

EC2 Security Group에서 8189 UDP와 TCP를 관제 브라우저·ROS 송출 PC가 사용하는
대역에 허용한다. 9997/9998은 열지 않는다. Docker 공개 포트는 UFW만으로 충분히
통제되지 않을 수 있으므로 Security Group 규칙도 반드시 확인한다.

```bash
dc() { docker compose --env-file .env.production -f docker-compose.prod.yml "$@"; }
bash docker/validate-media-production.sh
dc up -d --wait mediamtx
dc up -d --no-deps --force-recreate --wait api
dc up -d --force-recreate nginx
dc exec -T nginx nginx -t
bash docker/smoke-media.sh
```

백엔드는 `STREAM_URLS`를 읽어 `PV_001` 차량의 `stream_url`로
`https://j15a205.p.ssafy.io/pv_001/whep`을 반환한다. 프런트는 이 필드를 그대로
WHEP 플레이어에 전달한다. `STREAM_URLS`는 API 시작 시 읽으므로 위 절차처럼
API 컨테이너를 재생성해야 한다. 현재 ROS publisher와 FE는 미디어 인증 헤더를 보내지
않으므로 publisher는 공인 IP로 제한하고 reader는 임시로 열어 둔다. 관제 JWT를
검증하는 MediaMTX 인증 callback은 후속 BE Story에서 적용한다.

HTTP 응답 확인만으로 완료 처리하지 않는다. ROS 카메라를
`https://j15a205.p.ssafy.io/pv_001/whip`으로 송출하고, 관제 브라우저에서 첫
디코딩 프레임과 `chrome://webrtc-internals`의 선택 candidate pair를 확인해야
한다.

## 10. Mock과 프론트 연결

**로컬 개발 PC**에서 [MOCK_LOGIC.md](MOCK_LOGIC.md)에 따라 Mock을 실행한다. 해당 PC의 로컬 `.env`에서 `MOCK_BACKEND_URL=https://j15a205.p.ssafy.io`, `INTERNAL_TOKEN`을 EC2와 동일하게 설정한다. 다른 로컬 필수 환경변수는 기존 개발 설정을 유지한다. EC2의 DB 비밀번호/JWT 서명키를 Mock PC로 복사할 필요는 없다. Mock 쪽 NODE_ENV는 development다.

INTERNAL_TOKEN은 지정된 로직/Mock 실행 담당자에게만 안전하게 전달한다. 프론트 브라우저 코드에는 넣지 않는다.

프론트는 서버 주소와 Socket.IO path `/ws/monitoring`을 사용하고, 연결 후 `message`로 `{ "type": "auth", "data": { "access_token": "로그인 토큰" } }`를 보낸다. 차량 path는 `/ws/vehicle`이다. path를 URL의 namespace처럼 붙이지 않는다.

로컬 확인용 검사 도구도 있다. 로컬 backend에서 `npm ci` 후, 테스트 계정 값을 환경변수 `SMOKE_LOGIN`, `SMOKE_PASSWORD`, `SMOKE_BASE_URL`에 설정하고 `node tests/deployment-smoke.cjs`를 실행한다. 내부 토큰이 있으면 차량 연결도 검사한다. 이 검사는 로그인 시각을 갱신하고 잠깐 관제 연결을 만든다. 차량 heartbeat 검사는 `SMOKE_VEHICLE=1`일 때만 켜며 실제 차량/Mock이 없는 시험 시간에만 사용한다.

확인할 시나리오: 로그인 → snapshot → Mock 연결 → 순찰 시작 → 실제 완료 보고 → 위치 갱신 → 사건 확정 → 철회/출동/인계 → 순찰 종료. Mock 종료 후 실제 로직 서버로 교체하는 검증은 별도다.

## 업데이트, 백업, 복구

아래는 사용자가 없는 점검 시간에 한다. 먼저 현재 Git 커밋을 `git rev-parse HEAD`로 기록하고 DB를 백업한다.

```bash
mkdir -p backups
chmod 700 backups
dc exec -T db sh -c 'pg_dump -U "$POSTGRES_USER" -d "$POSTGRES_DB" -Fc -f /tmp/eagleeye-backup.dump'
dc cp db:/tmp/eagleeye-backup.dump "backups/eagleeye-$(date +%Y%m%d-%H%M%S).dump"
chmod 600 backups/*.dump
```

백업은 Git에서 제외된다. 날짜가 다른 파일로 생성했는지 확인하고, 별도 안전한 저장소에도 복사한다. `.env.production`도 접근 제한된 별도 장소에 보관한다. DB 백업은 인증서/환경변수까지 포함하지 않는다.

병합된 develop 배포:

```bash
git -c credential.helper= fetch origin
git switch develop
git merge --ff-only origin/develop
dc up -d --build --wait db api
dc up -d --force-recreate nginx
curl -fsS https://j15a205.p.ssafy.io/health/db
```

이 Compose는 최초 DB 생성만 처리한다. 이후 SQL 파일이 바뀌었다고 기존 DB가 자동 변경되지 않는다. 스키마 변경이 있는 배포는 별도 마이그레이션 계획부터 필요하다.

단순 재시작은 `dc restart api nginx`다. 재시작 직후 health 검사와 Socket.IO 재연결을 확인한다. 컨테이너가 교체될 때 Nginx는 Docker DNS로 API 주소를 다시 조회한다.

코드 롤백은 미커밋 변경이 없는지 확인하고 기록해 둔 정상 커밋으로 `git switch --detach 정상커밋값` 후 같은 빌드·실행 절차를 수행한다. DB 스키마가 바뀌었으면 코드만 되돌려서는 안 된다.

DB 복원은 기존 DB를 바로 덮어쓰지 않는다. 점검 시간에 별도 임시 DB를 만들고 아래 흐름으로 백업부터 검증한다. `검사DB이름`과 `백업파일경로`는 실제 값으로 바꾼다.

```bash
dc cp 백업파일경로 db:/tmp/restore-check.dump
dc exec db sh -c 'createdb -U "$POSTGRES_USER" 검사DB이름'
dc exec db sh -c 'pg_restore --exit-on-error --no-owner -U "$POSTGRES_USER" -d 검사DB이름 /tmp/restore-check.dump'
```

검사 DB에서 테이블·행 수를 확인한 뒤 실제 전환 방법과 중단 시간을 결정한다. 운영 DB에 `--clean` 복원을 무심코 실행하지 않는다. `down -v`, 볼륨 prune, DB 초기화는 평소 배포 절차가 아니다.

## 완료 판정과 남은 검증

로컬 운영 구성 검사 결과는 [검증 기록](tests/DEPLOYMENT_VALIDATION.md)에 적는다. EC2 인증서 발급·외부 접속·자동 갱신 시험은 실제 EC2에서 완료해야 한다. 이것들이 남아 있으면 Story 167은 진행 중이다.

참고: [Nginx WebSocket 프록시](https://nginx.org/en/docs/http/websocket.html), [Certbot 사용 안내](https://eff-certbot.readthedocs.io/en/stable/using.html), [Node.js 지원 일정](https://github.com/nodejs/Release). 운영은 지원 중인 Node 22를 쓰며 개발 Docker 기본값은 유지한다.
