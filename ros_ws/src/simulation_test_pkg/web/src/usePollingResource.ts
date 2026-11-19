import { useEffect, useRef, useState } from "react";

// A changing live timestamp updates the next request without invalidating an
// in-flight response. Only a resource change (run/seek window) cancels it.
export function usePollingResource<T>(
  key: string,
  load: (signal: AbortSignal) => Promise<T>,
  initial: T,
  interval?: number,
) {
  const latest = useRef(load);
  latest.current = load;
  const [result, setResult] = useState<{ key: string; value: T } | null>(null);
  const [pending, setPending] = useState<string | null>(null);
  const [failure, setFailure] = useState<{
    key: string;
    message: string;
  } | null>(null);
  useEffect(() => {
    const controller = new AbortController();
    let timer: ReturnType<typeof setTimeout> | undefined;
    const request = async () => {
      setPending(key);
      try {
        const value = await latest.current(controller.signal);
        if (!controller.signal.aborted) {
          setResult({ key, value });
          setFailure(null);
        }
      } catch (error) {
        if (!controller.signal.aborted) {
          setFailure({ key, message: (error as Error).message });
        }
      } finally {
        if (!controller.signal.aborted) {
          setPending(null);
          if (interval !== undefined) timer = setTimeout(request, interval);
        }
      }
    };
    void request();
    return () => {
      controller.abort();
      clearTimeout(timer);
    };
  }, [key, interval]);
  return {
    data: result?.key === key ? result.value : initial,
    loading: pending === key,
    error: failure?.key === key ? failure.message : "",
  };
}
