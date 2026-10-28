import type { DriverKind, IDriverStatus } from '../autonomy/learned/types';

const MODEL_MISSING_TITLE = 'Model not trained yet';

const DRIVER_BUTTONS: readonly { readonly kind: DriverKind; readonly label: string }[] = [
  { kind: 'neural', label: 'Neural network' },
  { kind: 'classical', label: 'Classical' },
];

function badgeText(status: IDriverStatus): string {
  const street = status.lastFallback?.streetName ?? 'an unnamed street';
  const count = status.fallbackCount > 1 ? ` ×${status.fallbackCount}` : '';

  return `Safety fallback: classical controller took over on ${street}${count}`;
}

export class DriverToggle {
  private readonly buttons = new Map<DriverKind, HTMLButtonElement>();
  private readonly badge: HTMLParagraphElement;
  private readonly textCache = new Map<HTMLElement, string>();
  private onSelect: (kind: DriverKind) => void = () => undefined;

  constructor(root: HTMLElement) {
    const group = document.createElement('div');
    group.className = 'segmented driver-toggle';
    group.setAttribute('role', 'group');
    group.setAttribute('aria-label', 'Driver');

    const caption = document.createElement('span');
    caption.className = 'driver-toggle-caption';
    caption.textContent = 'Driver';

    for (const { kind, label } of DRIVER_BUTTONS) {
      const button = document.createElement('button');
      button.type = 'button';
      button.textContent = label;
      button.setAttribute('aria-pressed', 'false');
      button.addEventListener('click', () => this.onSelect(kind));
      this.buttons.set(kind, button);
      group.append(button);
    }

    this.badge = document.createElement('p');
    this.badge.className = 'driver-badge';
    this.badge.setAttribute('role', 'status');
    this.badge.hidden = true;

    const row = document.createElement('div');
    row.className = 'driver-toggle-row';
    row.append(caption, group);
    root.replaceChildren(row, this.badge);
  }

  setSelectHandler(handler: (kind: DriverKind) => void): void {
    this.onSelect = handler;
  }

  render(status: IDriverStatus, neuralAvailable: boolean, selectedKind: DriverKind = status.kind): void {
    for (const [kind, button] of this.buttons) {
      button.setAttribute('aria-pressed', String(kind === selectedKind));
    }

    const neuralButton = this.buttons.get('neural');

    if (neuralButton) {
      neuralButton.disabled = !neuralAvailable;
      neuralButton.title = neuralAvailable ? '' : MODEL_MISSING_TITLE;
    }

    const showBadge = status.fallbackCount > 0;
    this.badge.hidden = !showBadge;

    if (showBadge) {
      this.setText(this.badge, badgeText(status));
    }
  }

  private setText(element: HTMLElement, text: string): void {
    if (this.textCache.get(element) === text) {
      return;
    }

    this.textCache.set(element, text);
    element.textContent = text;
  }
}
