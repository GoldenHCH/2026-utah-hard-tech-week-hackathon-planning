import { formatClock, formatClockHour, formatDuration } from './ride-panel-model';
import type { OwnerWindowView, RidePanelHandlers, RidePanelModel, RideStep, TimeScale } from './ride-panel-model';

const PICKUP_PLACEHOLDER = 'Tap a road to set your pickup';
const DROPOFF_PLACEHOLDER_AFTER_PICKUP = 'Now tap the drop-off';
const DROPOFF_PLACEHOLDER_BEFORE_PICKUP = 'Then tap the drop-off';
const EMPTY_VALUE = '–';
const MARKER_POSITION_PRECISION = 10;
const DENSE_TICK_SPAN_HOURS = 6;

interface StepElements {
  readonly item: HTMLLIElement;
  readonly time: HTMLSpanElement;
}

interface WindowMarker {
  readonly marker: HTMLElement;
  readonly legendItem: HTMLElement;
  readonly legendValue: HTMLElement;
}

function isTimeScale(value: number): value is TimeScale {
  return value === 1 || value === 5 || value === 20;
}

function formatOptionalDuration(seconds: number | null): string {
  return seconds === null ? EMPTY_VALUE : formatDuration(seconds);
}

function windowFraction(ownerWindow: OwnerWindowView, atSeconds: number): number {
  const span = ownerWindow.closesAtSeconds - ownerWindow.opensAtSeconds;
  if (span <= 0) {
    return 0;
  }
  return Math.min(1, Math.max(0, (atSeconds - ownerWindow.opensAtSeconds) / span));
}

function percentLabel(fraction: number): string {
  return `${Math.round(fraction * 100 * MARKER_POSITION_PRECISION) / MARKER_POSITION_PRECISION}%`;
}

export class RidePanel {
  private readonly root: HTMLElement;
  private readonly textCache = new Map<Element, string>();
  private readonly attributeCache = new Map<Element, Map<string, string | null>>();
  private readonly stepElements = new Map<string, StepElements>();
  private stepSignature = '';
  private tickSignature = '';
  private summarySignature = '';
  private chaseAutoChecked: boolean | null = null;

  private readonly sheetHandle: HTMLButtonElement;
  private readonly hint: HTMLElement;
  private readonly pickupRow: HTMLElement;
  private readonly pickupLabel: HTMLElement;
  private readonly dropoffRow: HTMLElement;
  private readonly dropoffLabel: HTMLElement;
  private readonly requestButton: HTMLButtonElement;
  private readonly resetButton: HTMLButtonElement;
  private readonly demoButton: HTMLButtonElement;
  private readonly busyMessage: HTMLElement;
  private readonly decisionCard: HTMLElement;
  private readonly decisionHeadline: HTMLElement;
  private readonly decisionDetail: HTMLElement;
  private readonly decisionLegs: HTMLElement;
  private readonly legToPickup: HTMLElement;
  private readonly legToDestination: HTMLElement;
  private readonly legToOwner: HTMLElement;
  private readonly legPredictedReturn: HTMLElement;
  private readonly stepList: HTMLOListElement;
  private readonly windowElapsed: HTMLElement;
  private readonly windowTicks: HTMLElement;
  private readonly nowMarker: WindowMarker;
  private readonly predictedMarker: WindowMarker;
  private readonly safeMarker: WindowMarker;
  private readonly actualMarker: WindowMarker;
  private readonly clockValue: HTMLElement;
  private readonly advanceButtons: readonly HTMLButtonElement[];
  private readonly timeScaleButtons: readonly HTMLButtonElement[];
  private readonly chaseAutoInput: HTMLInputElement;
  private readonly narration: HTMLElement;
  private readonly summaryCard: HTMLElement;
  private readonly summaryTitle: HTMLElement;
  private readonly summaryRows: HTMLElement;

  constructor(root: HTMLElement, handlers: RidePanelHandlers) {
    this.root = root;
    this.sheetHandle = this.requireElement<HTMLButtonElement>('#ride-sheet-handle');
    this.hint = this.requireElement('#ride-hint');
    this.pickupRow = this.requireElement('#ride-pickup');
    this.pickupLabel = this.requireElement('#ride-pickup-label');
    this.dropoffRow = this.requireElement('#ride-dropoff');
    this.dropoffLabel = this.requireElement('#ride-dropoff-label');
    this.requestButton = this.requireElement<HTMLButtonElement>('#ride-request');
    this.resetButton = this.requireElement<HTMLButtonElement>('#ride-reset');
    this.demoButton = this.requireElement<HTMLButtonElement>('#ride-demo');
    this.busyMessage = this.requireElement('#ride-busy');
    this.decisionCard = this.requireElement('#ride-decision');
    this.decisionHeadline = this.requireElement('#ride-decision-headline');
    this.decisionDetail = this.requireElement('#ride-decision-detail');
    this.decisionLegs = this.requireElement('#ride-decision-legs');
    this.legToPickup = this.requireElement('#ride-leg-pickup');
    this.legToDestination = this.requireElement('#ride-leg-destination');
    this.legToOwner = this.requireElement('#ride-leg-owner');
    this.legPredictedReturn = this.requireElement('#ride-leg-return');
    this.stepList = this.requireElement<HTMLOListElement>('#ride-steps');
    this.windowElapsed = this.requireElement('#owner-window-elapsed');
    this.windowTicks = this.requireElement('#owner-window-ticks');
    this.nowMarker = this.requireMarker('now');
    this.predictedMarker = this.requireMarker('predicted');
    this.safeMarker = this.requireMarker('safe');
    this.actualMarker = this.requireMarker('actual');
    this.clockValue = this.requireElement('#ride-clock');
    this.advanceButtons = [...root.querySelectorAll<HTMLButtonElement>('[data-advance-seconds]')];
    this.timeScaleButtons = [...root.querySelectorAll<HTMLButtonElement>('[data-time-scale]')];
    this.chaseAutoInput = this.requireElement<HTMLInputElement>('#ride-chase-auto');
    this.narration = this.requireElement('#ride-narration');
    this.summaryCard = this.requireElement('#ride-summary');
    this.summaryTitle = this.requireElement('#ride-summary-title');
    this.summaryRows = this.requireElement('#ride-summary-rows');

    this.sheetHandle.addEventListener('click', () => {
      const expanded = this.root.dataset['expanded'] !== 'true';
      this.root.dataset['expanded'] = String(expanded);
      this.sheetHandle.setAttribute('aria-expanded', String(expanded));
      this.sheetHandle.setAttribute('aria-label', expanded ? 'Collapse ride details' : 'Expand ride details');
    });
    this.requestButton.addEventListener('click', () => handlers.onRequestRide());
    this.resetButton.addEventListener('click', () => handlers.onReset());
    this.demoButton.addEventListener('click', () => handlers.onRunDemo());
    for (const button of this.advanceButtons) {
      button.addEventListener('click', () => {
        const seconds = Number(button.dataset['advanceSeconds']);
        if (Number.isFinite(seconds) && seconds > 0) {
          handlers.onAdvanceClock(seconds);
        }
      });
    }
    for (const button of this.timeScaleButtons) {
      button.addEventListener('click', () => {
        const scale = Number(button.dataset['timeScale']);
        if (isTimeScale(scale)) {
          handlers.onTimeScale(scale);
        }
      });
    }
    this.chaseAutoInput.addEventListener('change', () => handlers.onChaseAutoToggle(this.chaseAutoInput.checked));
  }

  render(model: RidePanelModel): void {
    this.setAttribute(this.root, 'data-phase', model.phase);
    this.setAttribute(this.root, 'data-driving', String(model.isDriving));

    this.setText(this.hint, model.hint ?? '');
    this.setHidden(this.hint, model.hint === null);
    this.renderStops(model);

    this.setDisabled(this.requestButton, !model.canRequest);
    this.setDisabled(this.resetButton, !model.canReset);
    this.setAttribute(this.demoButton, 'aria-pressed', String(model.demo.running));

    this.setText(this.busyMessage, model.busyMessage ?? '');
    this.setHidden(this.busyMessage, model.busyMessage === null);

    this.renderDecision(model);
    this.renderSteps(model.steps);
    this.renderOwnerWindow(model.window);

    this.setText(this.clockValue, formatClock(model.window.nowSeconds));
    for (const button of this.advanceButtons) {
      this.setDisabled(button, !model.canAdvanceClock);
    }
    for (const button of this.timeScaleButtons) {
      this.setAttribute(button, 'aria-pressed', String(Number(button.dataset['timeScale']) === model.timeScale));
    }
    if (this.chaseAutoChecked !== model.chaseCameraAuto) {
      this.chaseAutoChecked = model.chaseCameraAuto;
      this.chaseAutoInput.checked = model.chaseCameraAuto;
    }

    const narrationText = model.demo.running ? model.demo.narration : null;
    this.setText(this.narration, narrationText ?? '');
    this.setHidden(this.narration, narrationText === null);

    this.renderSummary(model.summary);
  }

  private renderStops(model: RidePanelModel): void {
    this.setText(this.pickupLabel, model.pickupLabel ?? PICKUP_PLACEHOLDER);
    this.setAttribute(this.pickupRow, 'data-empty', String(model.pickupLabel === null));
    const dropoffPlaceholder =
      model.pickupLabel === null ? DROPOFF_PLACEHOLDER_BEFORE_PICKUP : DROPOFF_PLACEHOLDER_AFTER_PICKUP;
    this.setText(this.dropoffLabel, model.dropoffLabel ?? dropoffPlaceholder);
    this.setAttribute(this.dropoffRow, 'data-empty', String(model.dropoffLabel === null));
    this.setAttribute(
      this.dropoffRow,
      'data-prompting',
      String(model.pickupLabel !== null && model.dropoffLabel === null),
    );
  }

  private renderDecision(model: RidePanelModel): void {
    const decision = model.decision;
    this.setHidden(this.decisionCard, decision === null);
    if (!decision) {
      return;
    }
    this.setAttribute(this.decisionCard, 'data-accepted', String(decision.accepted));
    this.setText(this.decisionHeadline, decision.headline);
    this.setText(this.decisionDetail, decision.detail);
    this.setHidden(this.decisionDetail, decision.detail === '');
    this.setHidden(this.decisionLegs, !decision.accepted);
    if (!decision.accepted) {
      return;
    }
    this.setText(this.legToPickup, formatOptionalDuration(decision.toPickupSeconds));
    this.setText(this.legToDestination, formatOptionalDuration(decision.toDestinationSeconds));
    this.setText(this.legToOwner, formatOptionalDuration(decision.toOwnerSeconds));
    const predictedReturn = model.window.predictedReturnAtSeconds;
    this.setText(this.legPredictedReturn, predictedReturn === null ? EMPTY_VALUE : formatClock(predictedReturn));
  }

  private renderSteps(steps: readonly RideStep[]): void {
    const signature = steps.map((step) => `${step.key}:${step.label}`).join('|');
    if (signature !== this.stepSignature) {
      this.stepSignature = signature;
      this.rebuildSteps(steps);
    }
    for (const step of steps) {
      const elements = this.stepElements.get(step.key);
      if (!elements) {
        continue;
      }
      this.setAttribute(elements.item, 'data-status', step.status);
      this.setAttribute(elements.item, 'aria-current', step.status === 'active' ? 'step' : null);
      this.setText(elements.time, step.atSeconds === null ? '' : formatClock(step.atSeconds));
    }
  }

  private rebuildSteps(steps: readonly RideStep[]): void {
    for (const elements of this.stepElements.values()) {
      this.forget(elements.item);
      this.forget(elements.time);
    }
    this.stepElements.clear();
    const items = steps.map((step) => {
      const item = document.createElement('li');
      item.className = 'ride-step';
      const marker = document.createElement('span');
      marker.className = 'ride-step-marker';
      marker.setAttribute('aria-hidden', 'true');
      const label = document.createElement('span');
      label.className = 'ride-step-label';
      label.textContent = step.label;
      const time = document.createElement('span');
      time.className = 'ride-step-time';
      item.append(marker, label, time);
      this.stepElements.set(step.key, { item, time });
      return item;
    });
    this.stepList.replaceChildren(...items);
  }

  private renderOwnerWindow(ownerWindow: OwnerWindowView): void {
    const tickSignature = `${ownerWindow.opensAtSeconds}-${ownerWindow.closesAtSeconds}`;
    if (tickSignature !== this.tickSignature) {
      this.tickSignature = tickSignature;
      this.rebuildTicks(ownerWindow);
    }
    const nowFraction = windowFraction(ownerWindow, ownerWindow.nowSeconds);
    this.setAttribute(this.windowElapsed, 'style', `width: ${percentLabel(nowFraction)}`);
    this.renderMarker(this.nowMarker, ownerWindow, ownerWindow.nowSeconds);
    this.renderMarker(this.predictedMarker, ownerWindow, ownerWindow.predictedReturnAtSeconds);
    this.renderMarker(this.safeMarker, ownerWindow, ownerWindow.latestSafeReturnAtSeconds);
    this.renderMarker(this.actualMarker, ownerWindow, ownerWindow.actualReturnAtSeconds);
  }

  private renderMarker(marker: WindowMarker, ownerWindow: OwnerWindowView, atSeconds: number | null): void {
    this.setHidden(marker.marker, atSeconds === null);
    this.setHidden(marker.legendItem, atSeconds === null);
    if (atSeconds === null) {
      return;
    }
    this.setAttribute(marker.marker, 'style', `left: ${percentLabel(windowFraction(ownerWindow, atSeconds))}`);
    this.setText(marker.legendValue, formatClock(atSeconds));
  }

  private rebuildTicks(ownerWindow: OwnerWindowView): void {
    const firstHour = Math.ceil(ownerWindow.opensAtSeconds / 3600);
    const lastHour = Math.floor(ownerWindow.closesAtSeconds / 3600);
    const labelEveryHours = lastHour - firstHour > DENSE_TICK_SPAN_HOURS ? 2 : 1;
    const ticks: HTMLElement[] = [];
    for (let hour = firstHour; hour <= lastHour; hour++) {
      const tick = document.createElement('span');
      tick.className = 'owner-window-tick';
      tick.style.left = percentLabel(windowFraction(ownerWindow, hour * 3600));
      if ((hour - firstHour) % labelEveryHours === 0) {
        tick.textContent = formatClockHour(hour * 3600);
      } else {
        tick.dataset['minor'] = 'true';
      }
      ticks.push(tick);
    }
    this.windowTicks.replaceChildren(...ticks);
  }

  private renderSummary(summary: RidePanelModel['summary']): void {
    this.setHidden(this.summaryCard, summary === null);
    if (!summary) {
      return;
    }
    this.setText(this.summaryTitle, summary.title);
    const signature = summary.rows.map((row) => `${row.label}\u0000${row.value}`).join('\u0001');
    if (signature === this.summarySignature) {
      return;
    }
    this.summarySignature = signature;
    const rows = summary.rows.map((row) => {
      const wrapper = document.createElement('div');
      const term = document.createElement('dt');
      term.textContent = row.label;
      const value = document.createElement('dd');
      value.textContent = row.value;
      wrapper.append(term, value);
      return wrapper;
    });
    this.summaryRows.replaceChildren(...rows);
  }

  private setText(element: Element, text: string): void {
    if (this.textCache.get(element) === text) {
      return;
    }
    this.textCache.set(element, text);
    element.textContent = text;
  }

  private setAttribute(element: Element, name: string, value: string | null): void {
    let attributes = this.attributeCache.get(element);
    if (!attributes) {
      attributes = new Map();
      this.attributeCache.set(element, attributes);
    }
    if (attributes.has(name) && attributes.get(name) === value) {
      return;
    }
    attributes.set(name, value);
    if (value === null) {
      element.removeAttribute(name);
    } else {
      element.setAttribute(name, value);
    }
  }

  private setHidden(element: Element, hidden: boolean): void {
    this.setAttribute(element, 'hidden', hidden ? '' : null);
  }

  private setDisabled(element: Element, disabled: boolean): void {
    this.setAttribute(element, 'disabled', disabled ? '' : null);
  }

  private forget(element: Element): void {
    this.textCache.delete(element);
    this.attributeCache.delete(element);
  }

  private requireElement<ElementType extends HTMLElement = HTMLElement>(selector: string): ElementType {
    const element = this.root.querySelector<ElementType>(selector);
    if (!element) {
      throw new Error(`Missing ride panel element ${selector} in index.html.`);
    }
    return element;
  }

  private requireMarker(name: string): WindowMarker {
    return {
      marker: this.requireElement(`[data-window-marker="${name}"]`),
      legendItem: this.requireElement(`[data-window-legend="${name}"]`),
      legendValue: this.requireElement(`[data-window-legend="${name}"] dd`),
    };
  }
}
