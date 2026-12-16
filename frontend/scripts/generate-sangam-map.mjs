import { mkdir, readFile, writeFile } from 'node:fs/promises'
import { dirname, resolve } from 'node:path'
import { fileURLToPath } from 'node:url'

const frontendRoot = resolve(dirname(fileURLToPath(import.meta.url)), '..')
const sourceRoot = resolve(frontendRoot, '../morai/MGeoData/R_KR_PR_Sangam_NoBuildings')
const outputPath = resolve(frontendRoot, 'public/maps/sangam.json')

const readJson = async (name) => JSON.parse(await readFile(resolve(sourceRoot, name), 'utf8'))
const round = (value) => Math.round(value * 100) / 100
const point2d = (point) => [round(point[0]), round(point[1])]

function simplify(points, minimumDistance) {
  if (points.length <= 2) return points.map(point2d)

  const result = [point2d(points[0])]
  let previous = points[0]
  const minimumSquared = minimumDistance * minimumDistance
  for (let index = 1; index < points.length - 1; index += 1) {
    const point = points[index]
    const dx = point[0] - previous[0]
    const dy = point[1] - previous[1]
    if (dx * dx + dy * dy < minimumSquared) continue
    result.push(point2d(point))
    previous = point
  }
  result.push(point2d(points.at(-1)))
  return result
}

const [linksSource, lanesSource, crosswalksSource, signalsSource] = await Promise.all([
  readJson('link_set.json'),
  readJson('lane_boundary_set.json'),
  readJson('singlecrosswalk_set.json'),
  readJson('traffic_light_set.json'),
])

const links = linksSource.map((link) => ({
  i: link.idx,
  v: link.max_speed ?? 0,
  p: simplify(link.points, 5),
}))
const lanes = lanesSource.map((lane) => ({
  i: lane.idx,
  c: (lane.lane_color ?? []).join(' ').toLowerCase(),
  s: (lane.lane_shape ?? []).join(' ').toLowerCase(),
  w: lane.lane_width ?? 0.15,
  p: simplify(lane.points, 4),
}))
const crosswalks = crosswalksSource.map((crosswalk) => ({
  i: crosswalk.idx,
  p: crosswalk.points.map(point2d),
}))
const signals = signalsSource.map((signal) => ({ i: signal.idx, p: point2d(signal.point) }))

const allPoints = links.flatMap((link) => link.p)
const xs = allPoints.map(([x]) => x)
const ys = allPoints.map(([, y]) => y)
const payload = {
  map: 'R_KR_PR_Sangam_NoBuildings',
  bounds: [Math.min(...xs), Math.min(...ys), Math.max(...xs), Math.max(...ys)],
  links,
  lanes,
  crosswalks,
  signals,
  stats: {
    links: links.length,
    lanes: lanes.length,
    points_raw: linksSource.reduce((sum, link) => sum + link.points.length, 0),
    points_drawn: links.reduce((sum, link) => sum + link.p.length, 0),
  },
}

await mkdir(dirname(outputPath), { recursive: true })
await writeFile(outputPath, JSON.stringify(payload))
console.log(`Generated ${outputPath}`)
console.log(payload.stats)
