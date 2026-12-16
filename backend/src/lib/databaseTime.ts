import type { Prisma } from '@prisma/client';

/** Round up to JS milliseconds, preserving ordering against PostgreSQL microseconds. */
export async function databaseTime(tx: Prisma.TransactionClient): Promise<Date> {
  const [row] = await tx.$queryRaw<{ now: Date }[]>`SELECT date_trunc('milliseconds', clock_timestamp()) + interval '1 millisecond' AS now`;
  return row.now;
}
