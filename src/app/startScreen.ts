/**
 * The page's start screen (index.html #start): what is loading, then a Start button. It covers the
 * 3D view until someone presses Start, so a visitor always has one obvious thing to do.
 */
export function startScreen() {
  const el = document.getElementById('start')!;
  const btn = document.getElementById('start-btn') as HTMLButtonElement;
  const status = document.getElementById('loading')!;
  return {
    /** a line under the button: loading progress, a hint, or what went wrong */
    status(text: string) {
      status.textContent = text;
    },
    /** everything is loaded: enable Start */
    ready(onStart: () => void, hint: string) {
      status.textContent = hint;
      btn.disabled = false;
      btn.onclick = onStart;
      btn.focus();
    },
    hide() {
      el.hidden = true;
    },
    show() {
      el.hidden = false;
    },
  };
}
