// Run only as an explicit operator action; never resets an existing password.
const { PrismaClient } = require('@prisma/client');
const bcrypt = require('bcryptjs');
const db = new PrismaClient();

async function main() {
  const login = process.env.BOOTSTRAP_LOGIN;
  const password = process.env.BOOTSTRAP_PASSWORD;
  const name = process.env.BOOTSTRAP_NAME || '관제 담당자';
  if (!login || login.length > 50 || !password || password.length < 16 ||
      Buffer.byteLength(password, 'utf8') > 72 || name.length > 50) {
    throw new Error('로그인 ID(1~50자), 이름(1~50자), 비밀번호(16자 이상/UTF-8 72바이트 이하)를 확인하세요.');
  }
  if (['operator01', 'operator02'].includes(login) || password === 'eagleeye1234') {
    throw new Error('운영에서는 개발용 계정을 사용하지 않습니다.');
  }
  const existing = await db.operators.findUnique({ where: { login_id: login } });
  if (existing) {
    console.log('기존 계정이 있습니다. 비밀번호와 활성 상태를 변경하지 않았습니다.');
    return;
  }
  await db.operators.create({ data: {
    login_id: login, password_hash: await bcrypt.hash(password, 12), operator_name: name,
  } });
  console.log('운영 관제 계정을 생성했습니다.');
}

main().catch(error => {
  // Prisma errors can contain query arguments; do not print them.
  console.error(error.name?.startsWith('Prisma') ? '계정 생성 실패: DB 상태와 중복 여부를 확인하세요.' : error.message);
  process.exitCode = 1;
}).finally(() => db.$disconnect());
