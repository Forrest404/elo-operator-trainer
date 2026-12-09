// What each CAD body weighs, from robot/materials.json and the makers' weights in robot/motors.json.

/** Plastic in a printed part (cm3): its walls, plus infill in whatever volume is left inside. */
export function printedVolume(volume, area, wall_mm, infill) {
  const walls = Math.min(volume, (area * wall_mm) / 10);
  return walls + infill * (volume - walls);
}

/** The first rule naming one of the path's parts, and the path down to that part. */
function partRule(path, parts) {
  const segs = path.split('+');
  for (const rule of parts ?? []) {
    const i = segs.findIndex((s) => s.includes(rule.match));
    if (i >= 0) return { rule, anchor: segs.slice(0, i + 1).join('+') };
  }
  return null;
}

/**
 * `items` are bodies: { path, appearance, volume (cm3), area (cm2) }. Returns their masses in kg
 * (same order), what each was weighed as, and the colours that had no material (volume by name).
 */
export function weigh(items, materials, motors) {
  const density = materials.densities_g_cm3;
  const masses = new Array(items.length).fill(0);
  const kinds = new Array(items.length).fill('');
  const unknown = {};
  const bought = new Map(); // anchor path -> { total kg, indices }

  const byMaterial = (i, material) => {
    const it = items[i];
    if (material === 'print') {
      const p = materials.print;
      masses[i] = (density[p.material] * printedVolume(it.volume, it.area, p.wall_mm, p.infill)) / 1000;
    } else {
      if (!(material in density)) throw new Error(`no density for material "${material}"`);
      masses[i] = (density[material] * it.volume) / 1000;
    }
    kinds[i] = material;
  };

  items.forEach((it, i) => {
    const hit = partRule(it.path, materials.parts);
    if (hit && (hit.rule.motor || hit.rule.mass_kg !== undefined)) {
      const total = hit.rule.motor ? motors.motors[hit.rule.motor]?.mass_kg : hit.rule.mass_kg;
      if (total === undefined) throw new Error(`no weight for part rule "${hit.rule.match}"`);
      if (!bought.has(hit.anchor)) bought.set(hit.anchor, { total, indices: [] });
      bought.get(hit.anchor).indices.push(i);
      kinds[i] = hit.rule.motor ? `motor ${hit.rule.motor}` : `part ${hit.rule.match}`;
      return;
    }
    if (hit?.rule.material) return byMaterial(i, hit.rule.material);
    const material = materials.appearances[it.appearance];
    if (material) return byMaterial(i, material);
    unknown[it.appearance ?? 'none'] = (unknown[it.appearance ?? 'none'] ?? 0) + it.volume;
    byMaterial(i, materials.fallback);
  });

  for (const { total, indices } of bought.values()) {
    const volume = indices.reduce((s, i) => s + items[i].volume, 0);
    for (const i of indices) masses[i] = (total * items[i].volume) / volume;
  }
  return { masses, kinds, unknown };
}
