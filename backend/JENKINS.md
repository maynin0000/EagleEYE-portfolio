# Jenkins 자동 배포 — Story 175

이 문서는 **이미 수동 배포가 성공한** `j15a205.p.ssafy.io`에 Jenkins를 붙이는 절차다. Story 189 이후에는 `develop`에 MR을 병합하면 Jenkins가 약 5분 안에 새 코드를 확인하고 **백엔드 API와 프론트 빌드 결과를 담은 이미지**를 교체한다. PostgreSQL 데이터, Nginx, HTTPS 인증서, 인증서 갱신 타이머는 건드리지 않는다.

## 어디에 입력하나요?

- **MobaXterm의 EagleEYE(ubuntu) 검은 터미널**: `sudo`, `docker`, `systemctl` 등 Ubuntu 명령
- **내 PC 브라우저의 Jenkins 화면**: 관리자 계정과 Pipeline 작업 설정
- **내 PC의 터미널 또는 MobaXterm 터널 화면**: Jenkins 화면을 안전하게 여는 SSH 터널

명령 앞의 `ubuntu@...$`는 복사하지 않는다. 실패하면 다음 단계로 넘어가지 않는다. 비밀번호·토큰·`.env.production` 내용은 채팅, 스크린샷, Git에 올리지 않는다.

## 1. 먼저 EC2 상태 확인 — MobaXterm

```bash
cd /srv/eagleeye/app/backend
docker compose --env-file .env.production -f docker-compose.prod.yml ps
curl -fsS https://j15a205.p.ssafy.io/health/db
sudo ufw status
sudo ss -lntp | grep -E ':(80|443|8080|8989) '
```

API/DB/Nginx가 정상이어야 한다. UFW는 `active`를 유지한다. 이미 8989나 8080을 쓰는 프로그램이 있으면 충돌을 조사한다. `docker compose down -v`나 `docker volume prune`은 실행하지 않는다.

## 2. Jenkins 설치 — MobaXterm

Ubuntu 24.04의 [Jenkins 공식 LTS 설치 절차](https://www.jenkins.io/doc/book/installing/linux/)를 사용한다. 이미 Java/Jenkins가 있으면 설치 명령을 다시 실행하기 전에 `java -version`과 `systemctl status jenkins --no-pager`부터 확인한다.

```bash
sudo apt update
sudo apt install -y fontconfig openjdk-21-jre git
java -version
sudo install -d -m 0755 /etc/apt/keyrings
sudo wget -O /etc/apt/keyrings/jenkins-keyring.asc https://pkg.jenkins.io/debian-stable/jenkins.io-2026.key
echo 'deb [signed-by=/etc/apt/keyrings/jenkins-keyring.asc] https://pkg.jenkins.io/debian-stable binary/' | sudo tee /etc/apt/sources.list.d/jenkins.list > /dev/null
sudo apt update
sudo apt install -y jenkins
```

Jenkins 웹 화면은 외부에 공개하지 않는다. `sudo systemctl edit jenkins`를 실행해 열린 편집기에 다음 두 줄을 넣고 저장한다. 설치 시 기본값 8080으로 잠깐 실행됐을 수 있으니 이 설정을 바로 적용한다.

```ini
[Service]
Environment="JENKINS_PORT=8989"
Environment="JENKINS_LISTEN_ADDRESS=127.0.0.1"
```

```bash
sudo systemctl daemon-reload
sudo systemctl restart jenkins
sudo systemctl status jenkins --no-pager
sudo ss -lntp | grep 8989
```

`127.0.0.1:8989`에서 기다려야 한다. `0.0.0.0:8989`라면 **Jenkins 접속을 진행하기 전에** systemd 설정을 고친다. UFW에 8989를 열지 않는다. 서버 안에서 `curl -I http://127.0.0.1:8989`로 확인한다. Jenkins는 기본 HTTP이므로 공용 인터넷에 그대로 공개하면 안 된다. [Jenkins 네트워크 설정](https://www.jenkins.io/doc/book/installing/initial-settings/).

## 3. 내 PC에서 Jenkins 화면 열기 — SSH 터널

터널은 내 PC의 8989를 **SSH 22를 통해** EC2 안의 127.0.0.1:8989에 연결한다. EC2의 8989 방화벽을 열 필요가 없다.

- MobaXterm 상단 `Tunneling` → `New SSH tunnel` → `Local port forwarding`
- `Forwarded port`: `8989`
- `Remote server`: `127.0.0.1`, `Remote port`: `8989`
- `SSH server`: `j15a205.p.ssafy.io`, `SSH login`: `ubuntu`, `SSH port`: `22`
- 기존 EagleEYE 세션에서 쓰는 같은 개인키를 지정하고 `Save` → `Start`
- **내 PC 브라우저**에서 `http://127.0.0.1:8989` 열기

터널이 안 열리면 MobaXterm 터널의 연결 상태와 위 `sudo ss -lntp | grep 8989`를 확인한다. EC2에서 `sudo cat /var/lib/jenkins/secrets/initialAdminPassword`로 첫 잠금해제 비밀번호를 확인해 **내 PC 브라우저의 Jenkins 화면**에 입력한다. `Install suggested plugins` 선택 후 관리자 계정을 만들고 비밀번호를 안전하게 보관한다. Jenkins URL은 터널에서 사용할 `http://127.0.0.1:8989/`로 설정할 수 있다. 브라우저를 닫아도 Jenkins 서비스는 서버에서 계속 돈다.

## 4. Jenkins 실행 계정 준비 — MobaXterm

Jenkins는 별도 Linux 사용자 `jenkins`로 실행한다. 이 계정이 Docker를 사용할 수 있도록 한다. **Docker 그룹 권한은 사실상 EC2 관리자 권한**이므로, Jenkins 관리자와 `develop` 병합 권한을 신뢰하는 사람에게만 준다. MR의 인프라·Pipeline 변경은 반드시 리뷰한다.

```bash
sudo usermod -aG docker jenkins
sudo install -d -m 700 -o jenkins -g jenkins /srv/eagleeye/releases
sudo install -d -m 700 -o jenkins -g jenkins /srv/eagleeye/secrets
sudo install -m 600 -o jenkins -g jenkins /srv/eagleeye/app/backend/.env.production /srv/eagleeye/secrets/backend.env
sudo systemctl restart jenkins
sudo -u jenkins docker ps
sudo -u jenkins test -r /srv/eagleeye/secrets/backend.env && echo 'Jenkins env access OK'
```

마지막 명령은 **내용이 아니라 읽기 가능 여부만** 확인한다. 원본 `.env.production`을 이동하거나 삭제하지 않는다. `sudo -u jenkins docker ps`가 권한 오류라면 `id jenkins`, `systemctl status jenkins`를 확인한다. 새 secrets 파일이 생겼으므로 원본 env를 바꾼 경우 두 파일을 안전하게 동기화하고 Jenkins를 다시 실행해야 한다.

## 5. Jenkins에 GitLab 읽기 권한 등록 — 내 PC 브라우저

GitLab 프로젝트에서 **read_repository만** 있는 Deploy Token을 사용한다. 토큰을 Git URL에 직접 넣지 않는다.

1. Jenkins 화면에서 `Manage Jenkins` → `Credentials` → `System` → `Global credentials` → `Add Credentials`.
2. `Kind: Username with password`를 고른다.
3. `Username`: GitLab Deploy Token의 사용자 이름. `Password`: 그 토큰 값.
4. `ID`: 예를 들어 `gitlab-eagleeye-readonly`. 저장한다.

이미 안전한 GitLab 읽기 전용 Credential이 있으면 재사용한다. 토큰이 없으면 GitLab 프로젝트의 `Settings → Repository → Deploy tokens`에서 만료일과 `read_repository` 범위로 만든다. 이름/메뉴는 GitLab 권한에 따라 다를 수 있다. 권한이 없으면 프로젝트 관리자에게 요청한다. **Deploy Key와 Deploy Token은 다른 것**이다. 이 안내는 HTTPS + Deploy Token 기준이다.

## 6. Pipeline 작업 만들기 — 내 PC 브라우저

**Story 175가 `develop`에 병합된 뒤** 설정한다. Jenkins `New Item` → 이름 `eagleeye-backend-develop` → `Pipeline` → OK.

1. `Pipeline` 영역의 `Definition`: `Pipeline script from SCM`.
2. `SCM`: `Git`.
3. `Repository URL`: `https://lab.ssafy.com/s15-mobility-autodriving-sub1/S15P21A205.git`.
4. `Credentials`: 5번에서 만든 읽기 전용 Credential.
5. `Branches to build`: `*/develop`.
6. `Script Path`: `backend/Jenkinsfile`.
7. 저장한다. `Build Now`를 **한 번** 눌러 첫 실행을 확인한다.

`Console Output`에서 `Checkout develop` → `Build and deploy app`이 성공해야 한다. `backend/Jenkinsfile`의 `pollSCM('H/5 * * * *')`가 약 5분마다 GitLab 변경을 확인한다. 변경이 있을 때만 빌드를 시작한다. GitLab webhook을 따로 열거나 8989를 외부에 노출할 필요가 없다. Jenkins가 두 번 동시에 배포하지 못하게 막았다. [Jenkins Pipeline 트리거 문서](https://www.jenkins.io/doc/book/pipeline/syntax/).

## 배포 중 실제로 일어나는 일

1. Jenkins가 `develop`의 **추적 중인 backend·frontend 파일만** `/srv/eagleeye/releases/<커밋>`에 복사한다. `공부용`, `명세서 모음`, `ai`는 배포하지 않는다.
2. 비밀 설정은 Git이 아니라 `/srv/eagleeye/secrets/backend.env`를 읽는다.
3. SQL 스키마가 이전 배포와 달라졌다면 자동 배포를 멈춘다. Nginx 설정이 달라진 경우에는 실행 중인 Nginx 컨테이너의 설정과 신규 파일이 바이트 단위로 같고 `nginx -t`가 통과할 때만 계속한다. Nginx 자체를 이 작업에서 교체하지 않는다.
4. 새 `eagleeye-api:<커밋>` 이미지를 빌드한다. 이 이미지에는 Vite가 만든 프론트 정적 파일도 들어간다. 빌드 실패 시 살아 있는 서비스는 그대로다.
5. 기존 `eagleeye-prod` 프로젝트의 `api`만 교체한다. Nginx는 같은 HTTPS 주소의 `/`를 API 컨테이너로 전달하고, API는 프론트 파일을 제공한다. DB/Nginx 볼륨은 유지한다.
6. 컨테이너 health와 HTTPS `/health`, `/health/db`, `/login`의 HTML 응답이 통과하면 `releases/current` 링크를 새 버전으로 바꾼다. 실패하면 직전 이미지로 자동 복구를 시도한다.

**배포 순간에는 API가 잠깐 끊기고 Socket.IO가 재연결될 수 있다.** 초기 MVP용 단일 서버 배포이지 무중단 배포는 아니다. 개발용 DB 시드나 운영 계정 재생성은 실행하지 않는다.

프론트는 별도 포트를 열지 않는다. `/api/v1/**`와 `/ws/monitoring`은 기존 백엔드 경로를 유지한다. `/login`, `/patrol/monitoring` 같은 프론트 주소는 직접 새로고침해도 HTML을 돌려준다. 운영 빌드에서는 개발용 Mock 로그인은 꺼진다.

## 실패했을 때 — MobaXterm

Jenkins의 `Console Output`을 먼저 보고, EC2에서 아래를 확인한다.

```bash
docker compose --env-file /srv/eagleeye/app/backend/.env.production -f /srv/eagleeye/app/backend/docker-compose.prod.yml ps
docker logs --tail 100 eagleeye-prod-api-1
curl -fsS https://j15a205.p.ssafy.io/health/db
readlink -f /srv/eagleeye/releases/current
```

SQL 변경이라는 메시지면 자동 재시도를 하지 말고 DB 마이그레이션과 백업을 계획한다. Nginx 불일치·설정 검사 실패라면 인증서 갱신 서비스까지 경로를 검토한 뒤 수동 배포한다. 실행 중인 컨테이너 설정과 신규 파일이 정확히 같고 유효할 때만 배포 스크립트가 통과한다. 빌드나 health 실패는 `releases/current`가 이전 정상 버전을 가리키는지 확인한다. 자동 복구도 실패했을 때만 이전 이미지와 Compose 경로를 확인해 수동 복구한다. **DB 볼륨은 지우지 않는다.**

첫 자동 배포 전 원본 `/srv/eagleeye/app`의 Git 코드는 남겨둔다. 인증서 갱신 타이머가 그 안의 스크립트를 사용하기 때문이다. 이후 변경된 코드가 자동 배포되더라도 원본 Git 브랜치는 자동으로 움직이지 않는다. 이 점을 혼동하지 않는다.
