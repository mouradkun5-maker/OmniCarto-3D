import { decodeBinaryFrame, type DecodedBinaryFrame } from "./binaryDecoder";
import type { TelemetrySnapshot } from "../types/studio";

export type WsConnectionState = "connected" | "reconnecting" | "disconnected";

export interface TelemetryWsCallbacks {
  onBinaryFrame: (frame: DecodedBinaryFrame) => void;
  onTelemetry: (snapshot: TelemetrySnapshot) => void;
  onStateChange: (state: WsConnectionState) => void;
}

/**
 * Auto-reconnecting WebSocket client for `/ws/telemetry` with exponential backoff.
 * Binary SoA frames bypass React state completely and feed `PointCloudScene` imperatively.
 */
export class TelemetryWsClient {
  private ws: WebSocket | null = null;
  private reconnectTimer: number | null = null;
  private backoffMs = 500;
  private readonly maxBackoffMs = 10_000;
  private disposed = false;
  private readonly callbacks: TelemetryWsCallbacks;

  constructor(callbacks: TelemetryWsCallbacks) {
    this.callbacks = callbacks;
  }

  public connect(): void {
    if (this.disposed) return;
    this.clearReconnectTimer();

    const proto = window.location.protocol === "https:" ? "wss:" : "ws:";
    const url = `${proto}//${window.location.host}/ws/telemetry`;

    try {
      const ws = new WebSocket(url);
      ws.binaryType = "arraybuffer";
      this.ws = ws;

      ws.onopen = () => {
        this.backoffMs = 500;
        this.callbacks.onStateChange("connected");
      };

      ws.onmessage = (ev: MessageEvent) => {
        if (ev.data instanceof ArrayBuffer) {
          try {
            const decoded = decodeBinaryFrame(ev.data);
            this.callbacks.onBinaryFrame(decoded);
          } catch (err) {
            console.warn("[TelemetryWs] Dropped invalid binary frame:", err);
          }
        } else if (typeof ev.data === "string") {
          try {
            const parsed = JSON.parse(ev.data);
            if (parsed?.type === "telemetry" && parsed.data) {
              this.callbacks.onTelemetry(parsed.data as TelemetrySnapshot);
            }
          } catch {
            // ignore malformed JSON
          }
        }
      };

      ws.onerror = () => {
        // onclose will trigger exponential backoff reconnect
      };

      ws.onclose = () => {
        this.ws = null;
        if (!this.disposed) {
          this.callbacks.onStateChange("reconnecting");
          this.scheduleReconnect();
        }
      };
    } catch {
      this.callbacks.onStateChange("reconnecting");
      this.scheduleReconnect();
    }
  }

  private scheduleReconnect(): void {
    this.clearReconnectTimer();
    const delay = this.backoffMs;
    this.backoffMs = Math.min(this.maxBackoffMs, this.backoffMs * 2);
    this.reconnectTimer = window.setTimeout(() => this.connect(), delay);
  }

  private clearReconnectTimer(): void {
    if (this.reconnectTimer !== null) {
      window.clearTimeout(this.reconnectTimer);
      this.reconnectTimer = null;
    }
  }

  public dispose(): void {
    this.disposed = true;
    this.clearReconnectTimer();
    if (this.ws) {
      this.ws.onclose = null;
      this.ws.close();
      this.ws = null;
    }
    this.callbacks.onStateChange("disconnected");
  }
}
