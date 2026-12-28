// The line under the pen (Draw & Drive). Metres in, metres out; no drawing here.
export const DS = 0.005;                    // m between samples, as on the server

const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);

/** Add samples every DS towards the pen; movement below DS only moves the tip (steadies the hand). */
export function extend(samples, pen) {
  for (let last = samples[samples.length - 1], d = dist(last, pen); d >= DS; d = dist(last, pen)) {
    last = [last[0] + (pen[0] - last[0]) * DS / d, last[1] + (pen[1] - last[1]) * DS / d];
    samples.push(last);
  }
}

/** Gaussian smoothing with both ends kept, so the line always reaches the pen: smooth without lag. */
export function smoothLine(samples, pen, sigmaM) {
  const p = dist(samples[samples.length - 1], pen) > 1e-6 ? [...samples, pen] : samples;
  const n = p.length, sig = sigmaM / DS, r = Math.min(Math.ceil(3 * sig), n - 1);
  if (n < 3) return p.slice();
  const k = [];
  let sum = 0;
  for (let j = -r; j <= r; j++) { k.push(Math.exp(-0.5 * (j / sig) ** 2)); sum += k[k.length - 1]; }
  const at = (i, c) => (i < 0 ? 2 * p[0][c] - p[-i][c] : i >= n ? 2 * p[n - 1][c] - p[2 * (n - 1) - i][c] : p[i][c]);
  return p.map((_, i) => {
    let x = 0, y = 0;
    for (let j = -r; j <= r; j++) { x += k[j + r] * at(i + j, 0); y += k[j + r] * at(i + j, 1); }
    return [x / sum, y / sum];
  });
}

/** Colour level of each point of `line`, read from a checked path that ends at the same place.
 *  null where the checked path does not run along the line (the car joins the drawing later). */
export function matchLevels(line, path, level) {
  const out = new Array(line.length).fill(null);
  let j = path.length - 1;
  for (let i = line.length - 1; i >= 0; i--) {
    while (j > 0 && dist(line[i], path[j - 1]) <= dist(line[i], path[j])) j--;
    if (dist(line[i], path[j]) < 0.012) out[i] = level[j];
  }
  return out;
}
