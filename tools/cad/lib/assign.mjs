// Which moving link each CAD part belongs to.

/** True when `path` is `prefix` or lies under it (paths are part names joined by '+'). */
export const under = (path, prefix) => path === prefix || path.startsWith(prefix + '+');

/**
 * A name may be written by how it starts, with "*" for the rest of the component's name
 * ("Gripper*:1"): it stands for the one name in `names` that starts and ends that way. What the
 * CAD adds to a name (a version, who drew it) then stays out of this repository.
 */
export function fullName(pattern, names) {
  const star = pattern.indexOf('*');
  if (star < 0) return pattern;
  const head = pattern.slice(0, star);
  const tail = pattern.slice(star + 1);
  const found = [...new Set(names)].filter((n) => n.length >= head.length + tail.length && n.startsWith(head) && n.endsWith(tail));
  if (found.length !== 1) throw new Error(`"${pattern}" fits ${found.length} names in the CAD, not one`);
  return found[0];
}

/** The same for a path (part names joined by '+'): only its outermost part may be written with "*". */
export function fullPath(path, topLevel) {
  const i = path.indexOf('+');
  return i < 0 ? fullName(path, topLevel) : fullName(path.slice(0, i), topLevel) + path.slice(i);
}

/**
 * `links` is a list of { name, parts: [paths] }. Returns a function giving the link whose listed
 * path is the longest one a part lies under, or null when no link lists it.
 */
export function makeAssigner(links) {
  const rules = [];
  for (const link of links) for (const prefix of link.parts ?? []) rules.push({ prefix, name: link.name });
  rules.sort((a, b) => b.prefix.length - a.prefix.length);
  return (path) => rules.find((r) => under(path, r.prefix))?.name ?? null;
}
