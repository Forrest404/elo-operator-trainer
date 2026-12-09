export interface LogLine {
  text: string;
  /** part of the newest message */
  newest: boolean;
}

/** Break one message into lines at spaces, each as long as `fits` allows (a single long word stays whole). */
function wrap(msg: string, fits: (s: string) => boolean): string[] {
  const lines: string[] = [];
  let line = '';
  for (const word of msg.split(' ')) {
    const next = line ? `${line} ${word}` : word;
    if (line && !fits(next)) {
      lines.push(line);
      line = word;
    } else line = next;
  }
  if (line) lines.push(line);
  return lines;
}

/**
 * The drill board's message lines: the newest messages, each whole and wrapped to the board's
 * width, filling at most `maxLines` lines, oldest first. A newest message longer than that keeps
 * its start.
 */
export function wrapLog(messages: string[], fits: (s: string) => boolean, maxLines: number): LogLine[] {
  const out: LogLine[] = [];
  for (let i = messages.length - 1; i >= 0; i--) {
    const lines = wrap(messages[i], fits);
    const newest = i === messages.length - 1;
    if (newest && lines.length >= maxLines) return lines.slice(0, maxLines).map((text) => ({ text, newest }));
    if (out.length + lines.length > maxLines) break;
    out.unshift(...lines.map((text) => ({ text, newest })));
  }
  return out;
}
