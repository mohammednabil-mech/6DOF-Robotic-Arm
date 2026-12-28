/** Minimal typed event emitter. */
export class Emitter<E extends object> {
  private handlers = new Map<keyof E, Array<(v: never) => void>>();

  on<K extends keyof E>(key: K, fn: (value: E[K]) => void): () => void {
    const list = this.handlers.get(key) ?? [];
    list.push(fn as (v: never) => void);
    this.handlers.set(key, list);
    return () => this.handlers.set(key, (this.handlers.get(key) ?? []).filter((h) => h !== fn));
  }

  emit<K extends keyof E>(key: K, value: E[K]): void {
    for (const h of this.handlers.get(key) ?? []) (h as (v: E[K]) => void)(value);
  }
}
