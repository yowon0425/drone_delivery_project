// services/api.ts
// 에뮬레이터 테스트: 10.0.2.2 = 호스트 PC
// 실기기 테스트:    호스트 PC의 실제 로컬 IP (예: 192.168.0.x)
// Tailscale 실기기: 100.67.28.117
const BASE_URL = "http://100.81.1.58:8000";
//const BASE_URL = "https://pc-oyj-1.taila2e247.ts.net";
/**
 * 텔레메트리 없음 가정.
 * 서버는 "앱이 바로 그릴 수 있는 값"을 준다:
 * - status: IDLE/MOVING/DELIVERING/RETURNING/ERROR
 * - battery: 0~100
 * - current_location: { x: 0~100, y: 0~100 }  (퍼센트 좌표)
 * - eta: string
 */
export type AppMissionState =
  | "IDLE"
  | "MOVING"
  | "DELIVERING"
  | "RETURNING"
  | "ERROR";

export interface DroneStatus {
  status: AppMissionState;
  battery: number; // 0~100
  current_location: {
    x: number; // 0~100 (퍼센트 좌표)
    y: number; // 0~100
  };
  eta: string;

  // 서버가 추가로 주면 앱에서 쓰기 편하게 optional로 받아둠
  message?: string;
  mission_id?: string;
  updated_at_ms?: number;
}

type HttpMethod = "GET" | "POST" | "PUT" | "PATCH" | "DELETE";

class ApiError extends Error {
  status?: number;
  detail?: any;
  constructor(message: string, status?: number, detail?: any) {
    super(message);
    this.name = "ApiError";
    this.status = status;
    this.detail = detail;
  }
}

const normalizeBase = (u: string) => (u.endsWith("/") ? u.slice(0, -1) : u);

function safeJson(text: string) {
  try {
    return JSON.parse(text);
  } catch {
    return text;
  }
}

async function request<T>(
  path: string,
  opts: {
    method?: HttpMethod;
    body?: any;
    timeoutMs?: number;
    headers?: Record<string, string>;
  } = {},
): Promise<T> {
  const url = `${normalizeBase(BASE_URL)}${path.startsWith("/") ? path : `/${path}`}`;
  const method = opts.method ?? "GET";
  const timeoutMs = opts.timeoutMs ?? 6000;

  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), timeoutMs);

  try {
    const res = await fetch(url, {
      method,
      headers: {
        "Content-Type": "application/json",
        ...(opts.headers ?? {}),
      },
      body: opts.body === undefined ? undefined : JSON.stringify(opts.body),
      signal: controller.signal,
    });

    const text = await res.text();
    const data = text ? safeJson(text) : null;

    if (!res.ok)
      throw new ApiError(`HTTP ${res.status}`, res.status, data ?? text);
    return data as T;
  } catch (e: any) {
    if (e?.name === "AbortError") throw new ApiError("Request timeout");
    if (e instanceof ApiError) throw e;
    throw new ApiError(e?.message ?? "Network error");
  } finally {
    clearTimeout(timer);
  }
}

// -------------------------
// Sanitize / Normalize helpers
// -------------------------

function clamp(n: number, lo: number, hi: number) {
  return Math.max(lo, Math.min(hi, n));
}

function numOr(v: any, fallback: number) {
  return typeof v === "number" && Number.isFinite(v) ? v : fallback;
}

function strOr(v: any, fallback: string) {
  return typeof v === "string" ? v : fallback;
}

function stateOr(v: any, fallback: AppMissionState): AppMissionState {
  const s = typeof v === "string" ? v : "";
  if (
    s === "IDLE" ||
    s === "MOVING" ||
    s === "DELIVERING" ||
    s === "RETURNING" ||
    s === "ERROR"
  )
    return s;
  return fallback;
}

/**
 * 서버에서 이상한 값/필드 누락이 오더라도
 * UI가 터지지 않게 "항상 안전한 DroneStatus"로 만든다.
 */
function normalizeDroneStatus(raw: any): DroneStatus {
  const status = stateOr(raw?.status, "ERROR");
  const battery = clamp(numOr(raw?.battery, 0), 0, 100);

  // UI 코드에서 Math.min(x, 90)을 하니, 여기서도 0~100을 보장해줌.
  const x = clamp(numOr(raw?.current_location?.x, 50), 0, 100);
  const y = clamp(numOr(raw?.current_location?.y, 50), 0, 100);

  const eta = strOr(raw?.eta, "");

  const out: DroneStatus = {
    status,
    battery,
    current_location: { x, y },
    eta,
  };

  // optional passthrough
  if (typeof raw?.message === "string") out.message = raw.message;
  if (typeof raw?.mission_id === "string") out.mission_id = raw.mission_id;
  if (typeof raw?.updated_at_ms === "number")
    out.updated_at_ms = raw.updated_at_ms;

  return out;
}

// -------------------------
// APIs
// -------------------------

// 1) 주문 전송 API
export const sendOrder = async (
  product: string,
  location: string,
  options?: { etaMinutes?: number },
) => {
  try {
    return await request<any>("/order", {
      method: "POST",
      body: {
        product,
        location,
        ...(options?.etaMinutes != null
          ? { eta_minutes: options.etaMinutes }
          : {}),
      },
      timeoutMs: 8000,
    });
  } catch (error) {
    console.error("주문 전송 실패:", error);
    throw error;
  }
};

// 2) 라즈베리파이 시작 API
export const startRaspberryPi = async () => {
  return request("/start", {
    method: "POST",
    timeoutMs: 10000,
  });
};

// 3) 드론 상태 조회 API
// - 텔레메트리 없는 상태에서는 "서버가 계산한 status/x/y/battery/eta"를 받아온다.
export const fetchDroneStatus = async (): Promise<DroneStatus> => {
  // 에러를 삼키지 않고 throw → tracking.tsx catch 블록이 실제로 실행됨
  const raw = await request<any>("/status", { timeoutMs: 2500 });
  return normalizeDroneStatus(raw);
};

// (선택) 서버 살아있는지 체크
export const fetchHealth = async (): Promise<{
  ok: boolean;
  ts_ms?: number;
} | null> => {
  try {
    return await request<{ ok: boolean; ts_ms?: number }>("/health", {
      timeoutMs: 2000,
    });
  } catch {
    return null;
  }
};

// -------------------------
// Buzzer (부저 감지) 관련 API
// -------------------------

export interface BuzzerStatus {
  detected: boolean;
  message?: string;
}

export const fetchBuzzerStatus = async (): Promise<BuzzerStatus> => {
  const raw = await request<any>("/buzzer", { timeoutMs: 2500 });
  return {
    detected:
      Boolean(raw?.detected) ||
      Boolean(raw?.buzzer) ||
      Boolean(raw?.buzzer_detected) ||
      false,
    message: strOr(raw?.message, ""),
  };
};

export const getBaseUrl = () => normalizeBase(BASE_URL);

// 배송 완료 확인 (앱 버튼 경로)
export const confirmDelivery = async (): Promise<{ ok: boolean; message?: string }> => {
  return request<{ ok: boolean; message?: string }>("/confirm_delivery", {
    method: "POST",
    timeoutMs: 5000,
  });
};

export const getCameraFrameUrl = (cacheBust: number) =>
  `${getBaseUrl()}/camera/frame?cb=${cacheBust}`;