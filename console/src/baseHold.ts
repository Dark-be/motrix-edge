export type Twist = [number, number, number];
type Timer = ReturnType<typeof setTimeout>;

/** One request in flight; release never queues another nonzero target. */
export class BaseHold {
    private target: Twist | null = null;
    private busy = false;
    private timer: Timer | undefined;
    private closed = false;
    private readonly send: (value: Twist) => Promise<void>;
    private readonly onError: (error: unknown) => void;
    private readonly schedule: (callback: () => void) => Timer;
    private readonly cancel: (timer: Timer) => void;
    constructor(
        send: (value: Twist) => Promise<void>,
        onError: (error: unknown) => void,
        schedule = (callback: () => void) => setTimeout(callback, 80),
        cancel = (timer: Timer) => clearTimeout(timer)
    ) {
        this.send = send;
        this.onError = onError;
        this.schedule = schedule;
        this.cancel = cancel;
    }

    start(value: Twist): boolean {
        if (this.closed || this.busy || this.target) return false;
        this.target = value;
        void this.pump();
        return true;
    }

    stop(force = false): void {
        const wasActive = this.target !== null || this.timer !== undefined;
        this.target = null;
        if (this.timer !== undefined) this.cancel(this.timer);
        this.timer = undefined;
        if ((wasActive || force) && !this.busy) void this.zero();
    }

    close(): void {
        this.closed = true;
        this.stop();
    }

    private async zero(): Promise<void> {
        this.busy = true;
        try {
            await this.send([0, 0, 0]);
        } catch (error) {
            this.onError(error);
        } finally {
            this.busy = false;
        }
    }

    private async pump(): Promise<void> {
        if (!this.target || this.closed) return;
        this.busy = true;
        const started = performance.now();
        try {
            await this.send(this.target);
            if (performance.now() - started > 200) throw new Error("底盘响应过慢，已停止刷新，请重新按下");
        } catch (error) {
            this.target = null;
            this.onError(error);
        } finally {
            this.busy = false;
        }
        if (!this.target || this.closed) {
            await this.zero();
            return;
        }
        this.timer = this.schedule(() => {
            this.timer = undefined;
            void this.pump();
        });
    }
}
