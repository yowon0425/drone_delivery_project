import {
  DroneStatus,
  confirmDelivery,
  fetchBuzzerStatus,
  fetchDroneStatus,
  startRaspberryPi,
} from "@/services/api";
import { useFocusEffect, useRouter } from "expo-router";
import React, { useCallback, useEffect, useRef, useState } from "react";
import {
  // Alert,  // ← Modal로 대체했으므로 더 이상 사용 안 함
  // Image,  // ← 카메라 섹션 주석 처리 시 같이 비활성화
  Modal,
  SafeAreaView,
  ScrollView,
  StyleSheet,
  Text,
  TouchableOpacity,
  View,
} from "react-native";

import { Colors } from "@/constants/theme";
import { useOrder } from "@/context/OrderContext";
import { useColorScheme } from "@/hooks/use-color-scheme";
// import { getCameraFrameUrl } from "@/services/api"; // ← 카메라 사용 시 주석 해제

// ─────────────────────────────────────────────
// 헬퍼 함수
// ─────────────────────────────────────────────
function statusColor(status: DroneStatus["status"], theme: any): string {
  switch (status) {
    case "MOVING":
    case "DELIVERING":
      return theme.primary;
    case "RETURNING":
      return theme.success;
    case "ERROR":
      return theme.error;
    default:
      return theme.icon;
  }
}

function statusLabel(status: DroneStatus["status"]): string {
  switch (status) {
    case "IDLE": return "대기중";
    case "MOVING": return "비행중";
    case "DELIVERING": return "배송중";
    case "RETURNING": return "귀환중";
    case "ERROR": return "연결 끊김";
    default: return status;
  }
}

function statusEmoji(status: DroneStatus["status"]): string {
  switch (status) {
    case "IDLE": return "🕐";
    case "MOVING": return "✈️";
    case "DELIVERING": return "📦";
    case "RETURNING": return "🏠";
    case "ERROR": return "⚠️";
    default: return "❓";
  }
}

/** 초 → "00:00" 형식 */
function formatElapsed(seconds: number): string {
  const m = Math.floor(seconds / 60).toString().padStart(2, "0");
  const s = (seconds % 60).toString().padStart(2, "0");
  return `${m}:${s}`;
}

// ─────────────────────────────────────────────
// 타입
// ─────────────────────────────────────────────
interface StatusLog {
  status: DroneStatus["status"];
  label: string;
  time: string;
}

// 단계 순서
const TIMELINE_STEPS: DroneStatus["status"][] = [
  "IDLE",
  "MOVING",
  "DELIVERING",
  "RETURNING",
];

// ─────────────────────────────────────────────
// 메인 컴포넌트
// ─────────────────────────────────────────────
export default function TrackingScreen() {
  const [droneStatus, setDroneStatus] = useState<DroneStatus | null>(null);
  const [connectionError, setConnectionError] = useState(false);

  // 부저 감지
  const [buzzerDetected, setBuzzerDetected] = useState(false);
  const [buzzerMessage, setBuzzerMessage] = useState("");

  // 배달 완료 상태
  const [deliveryDone, setDeliveryDone] = useState(false);
  const deliveryDoneRef = useRef(false);

  // 배달 도착 모달 (Alert 대체)
  const [deliveryModalVisible, setDeliveryModalVisible] = useState(false);

  // ── 카메라 (사용 시 아래 주석 전체 해제) ──────────────
  // const [camUrl, setCamUrl] = useState<string>("");
  // const [camLive, setCamLive] = useState(false);
  // ──────────────────────────────────────────────────────

  // 경과 시간 (초)
  const [elapsedSec, setElapsedSec] = useState(0);
  const orderStartRef = useRef<number | null>(null);

  // 상태 변화 로그
  const [statusLog, setStatusLog] = useState<StatusLog[]>([]);
  const prevStatusRef = useRef<DroneStatus["status"] | null>(null);

  const failCountRef = useRef(0);
  const FAIL_THRESHOLD = 3;

  const colorScheme = useColorScheme();
  const theme = Colors[colorScheme ?? "light"];
  const { hasActiveOrder } = useOrder();
  const router = useRouter();

  // ─── 경과 타이머 ───────────────────────────
  useEffect(() => {
    if (!hasActiveOrder) return;
    if (orderStartRef.current === null) {
      orderStartRef.current = Date.now();
    }
    const timer = setInterval(() => {
      setElapsedSec(
        Math.floor((Date.now() - (orderStartRef.current ?? Date.now())) / 1000)
      );
    }, 1000);
    return () => clearInterval(timer);
  }, [hasActiveOrder]);

  // ─── 라즈베리파이 시동 (한 번만) ──────────────────
  const startedRef = useRef(false);
  useEffect(() => {
    if (!hasActiveOrder) return;
    if (startedRef.current) return;
    startedRef.current = true;
    startRaspberryPi().catch((e) =>
      console.warn("Raspberry Pi 시동 요청 실패", e)
    );
  }, [hasActiveOrder]);

  // ─── 1) 드론 상태 폴링 ───────────────────────
  useFocusEffect(
    useCallback(() => {
      if (!hasActiveOrder) return;
      let isActive = true;

      const poll = async () => {
        try {
          const data = await fetchDroneStatus();
          if (!isActive) return;

          failCountRef.current = 0;
          setConnectionError(false);

          if (data.status !== prevStatusRef.current) {
            prevStatusRef.current = data.status;
            setStatusLog((prev) => [
              {
                status: data.status,
                label: statusLabel(data.status),
                time: new Date().toLocaleTimeString(),
              },
              ...prev,
            ]);

            // DELIVERING 진입 → 모달 열기
            if (data.status === "DELIVERING" && !deliveryDoneRef.current) {
              setDeliveryModalVisible(true);
            }

            // RETURNING 진입 → 모달 닫기 + 자동 배송 완료 처리
            if (data.status === "RETURNING" && !deliveryDoneRef.current) {
              setDeliveryModalVisible(false);
              deliveryDoneRef.current = true;
              setDeliveryDone(true);
            }
          }

          setDroneStatus(data);
        } catch {
          if (!isActive) return;
          failCountRef.current += 1;
          if (failCountRef.current >= FAIL_THRESHOLD) {
            setConnectionError(true);
            setDroneStatus((prev: DroneStatus | null) =>
              prev ? { ...prev, status: "ERROR" } : null
            );
          }
        }
      };

      poll();
      const interval = setInterval(poll, 1000);
      return () => {
        isActive = false;
        clearInterval(interval);
      };
    }, [hasActiveOrder])
  );

  // ── 카메라 URL 폴링 (사용 시 아래 주석 전체 해제) ──────
  // useFocusEffect(
  //   useCallback(() => {
  //     if (!hasActiveOrder) return;
  //     let isActive = true;
  //     const tick = () => {
  //       if (!isActive) return;
  //       setCamUrl(getCameraFrameUrl(Date.now()));
  //     };
  //     tick();
  //     const interval = setInterval(tick, 500);
  //     return () => {
  //       isActive = false;
  //       clearInterval(interval);
  //     };
  //   }, [hasActiveOrder])
  // );
  // ──────────────────────────────────────────────────────

  // ─── 3) 부저 감지 폴링 ────────────────────────
  useFocusEffect(
    useCallback(() => {
      if (!hasActiveOrder) return;
      let isActive = true;
      const pollBuzzer = async () => {
        try {
          const buzzer = await fetchBuzzerStatus();
          if (!isActive) return;
          setBuzzerDetected(buzzer.detected);
          setBuzzerMessage(buzzer.message ?? "");
        } catch { }
      };
      pollBuzzer();
      const interval = setInterval(pollBuzzer, 1000);
      return () => {
        isActive = false;
        clearInterval(interval);
      };
    }, [hasActiveOrder])
  );

  const dynamicStyles = createStyles(theme);
  const isError = connectionError || droneStatus?.status === "ERROR";
  const battery = droneStatus?.battery ?? 0;
  const currentStatus = droneStatus?.status ?? "IDLE";
  const currentStepIdx = TIMELINE_STEPS.indexOf(
    isError ? "IDLE" : currentStatus
  );

  // ─────────────────────────────────────────────
  // 주문 없음 → 게이트 화면
  // ─────────────────────────────────────────────
  if (!hasActiveOrder) {
    return (
      <SafeAreaView
        style={[
          dynamicStyles.container,
          { justifyContent: "center", alignItems: "center" },
        ]}
      >
        <Text style={{ fontSize: 56, marginBottom: 20 }}>🚁</Text>
        <Text
          style={{
            fontSize: 18,
            fontWeight: "800",
            color: theme.text,
            marginBottom: 8,
          }}
        >
          배송 조회
        </Text>
        <Text
          style={{
            fontSize: 14,
            color: theme.icon,
            textAlign: "center",
            marginBottom: 32,
            paddingHorizontal: 40,
          }}
        >
          주문을 먼저 완료해야{`\n`}배송 현황을 확인할 수 있습니다.
        </Text>
        <TouchableOpacity
          onPress={() => router.push("/")}
          style={{
            backgroundColor: theme.primary,
            paddingHorizontal: 32,
            paddingVertical: 14,
            borderRadius: 14,
          }}
        >
          <Text style={{ color: "#fff", fontWeight: "700", fontSize: 15 }}>
            주문하러 가기
          </Text>
        </TouchableOpacity>
      </SafeAreaView>
    );
  }

  // ─────────────────────────────────────────────
  // 메인 화면
  // ─────────────────────────────────────────────
  return (
    <SafeAreaView style={dynamicStyles.container}>
      <ScrollView contentContainerStyle={dynamicStyles.content}>
        <Text style={dynamicStyles.title}>실시간 배송 현황</Text>

        {/* ① 연결 오류 배너 */}
        {isError && (
          <View style={[dynamicStyles.banner, { backgroundColor: theme.error }]}>
            <Text style={dynamicStyles.bannerText}>
              ⚠️ 드론과 연결이 끊겼습니다
            </Text>
          </View>
        )}

        {/* ② 귀환 중 배너 */}
        {currentStatus === "RETURNING" && (
          <View
            style={[dynamicStyles.banner, { backgroundColor: theme.success }]}
          >
            <Text style={dynamicStyles.bannerText}>
              🏠 드론이 귀환 중입니다!
            </Text>
          </View>
        )}

        {/* ③ server message */}
        {droneStatus?.message && (
          <View style={dynamicStyles.messageBanner}>
            <Text style={dynamicStyles.messageText}>
              💬 {droneStatus.message}
            </Text>
          </View>
        )}

        {/* ④ 배달 단계 타임라인 */}
        <View style={dynamicStyles.timelineCard}>
          <Text style={dynamicStyles.cardTitle}>배달 단계</Text>
          <View style={dynamicStyles.timelineRow}>
            {TIMELINE_STEPS.map((step, idx) => {
              const isDone = !isError && currentStepIdx > idx;
              const isCurrent = !isError && currentStepIdx === idx;
              return (
                <React.Fragment key={step}>
                  <View style={dynamicStyles.timelineStep}>
                    <View
                      style={[
                        dynamicStyles.timelineDot,
                        isDone && { backgroundColor: theme.success },
                        isCurrent && {
                          backgroundColor: theme.primary,
                          transform: [{ scale: 1.25 }],
                        },
                      ]}
                    >
                      <Text style={dynamicStyles.timelineDotText}>
                        {isDone ? "✓" : statusEmoji(step)}
                      </Text>
                    </View>
                    <Text
                      style={[
                        dynamicStyles.timelineLabel,
                        isCurrent && {
                          color: theme.primary,
                          fontWeight: "800",
                        },
                        isDone && { color: theme.success },
                      ]}
                    >
                      {statusLabel(step)}
                    </Text>
                  </View>
                  {idx < TIMELINE_STEPS.length - 1 && (
                    <View
                      style={[
                        dynamicStyles.timelineLine,
                        (isDone || isCurrent) && {
                          backgroundColor: theme.primary,
                        },
                      ]}
                    />
                  )}
                </React.Fragment>
              );
            })}
          </View>
        </View>

        {/* ⑤ 경과 시간 + ETA 행 */}
        <View style={dynamicStyles.rowCards}>
          <View style={[dynamicStyles.halfCard, { marginRight: 8 }]}>
            <Text style={dynamicStyles.halfCardLabel}>⏱ 경과 시간</Text>
            <Text style={dynamicStyles.halfCardValue}>
              {formatElapsed(elapsedSec)}
            </Text>
          </View>
          <View style={[dynamicStyles.halfCard, { marginLeft: 8 }]}>
            <Text style={dynamicStyles.halfCardLabel}>🎯 도착 예정</Text>
            <Text style={[dynamicStyles.halfCardValue, { color: theme.primary }]}>
              {droneStatus?.eta || "계산 중..."}
            </Text>
          </View>
        </View>

        {/* ⑥ 카메라 피드 (사용 시 아래 주석 전체 해제) */}
        {/* ──────────────────────────────────────────────
        <View style={dynamicStyles.cameraBox}>
          <View style={dynamicStyles.cameraTitleRow}>
            <Text style={dynamicStyles.cameraTitle}>카메라</Text>
            {camLive && (
              <View style={dynamicStyles.liveBadge}>
                <View style={dynamicStyles.liveDot} />
                <Text style={dynamicStyles.liveText}>LIVE</Text>
              </View>
            )}
          </View>
          {camUrl ? (
            <Image
              source={{ uri: camUrl }}
              style={dynamicStyles.cameraImg}
              resizeMode="cover"
              onLoad={() => setCamLive(true)}
              onError={() => setCamLive(false)}
            />
          ) : (
            <View style={dynamicStyles.cameraPlaceholder}>
              <Text style={{ color: theme.icon }}>프레임 수신 대기중...</Text>
            </View>
          )}
        </View>
        ────────────────────────────────────────────── */}

        {/* ⑦ 배터리 바 */}
        <View style={dynamicStyles.infoBox}>
          <View style={dynamicStyles.statusHeader}>
            <Text
              style={[
                dynamicStyles.statusBadge,
                { backgroundColor: statusColor(currentStatus, theme) },
              ]}
            >
              {statusLabel(currentStatus)}
            </Text>
            {droneStatus?.updated_at_ms && (
              <Text style={dynamicStyles.tsSmall}>
                서버 기준{" "}
                {new Date(droneStatus.updated_at_ms).toLocaleTimeString()}
              </Text>
            )}
          </View>

          <View style={dynamicStyles.batteryWrapper}>
            <Text style={dynamicStyles.batteryLabel}>배터리</Text>
            <View style={dynamicStyles.batteryBarBg}>
              <View
                style={[
                  dynamicStyles.batteryBarFill,
                  {
                    width: `${battery}%` as any,
                    backgroundColor:
                      battery < 20
                        ? theme.error
                        : battery < 50
                          ? "#f59e0b"
                          : theme.success,
                  },
                ]}
              />
            </View>
            <Text
              style={[
                dynamicStyles.batteryPercent,
                { color: battery < 20 ? theme.error : theme.success },
              ]}
            >
              {battery}%
            </Text>
          </View>
        </View>

        {/* ⑧ 부저 감지 배너 */}
        {buzzerDetected && (
          <View
            style={[dynamicStyles.banner, { backgroundColor: theme.primary }]}
          >
            <Text style={dynamicStyles.bannerText}>
              📢 물건을 받으려면 드론 뒤에 손을 대세요.
            </Text>
            {buzzerMessage ? (
              <Text style={dynamicStyles.bannerSubText}>{buzzerMessage}</Text>
            ) : null}
          </View>
        )}

        {/* ⑨ DELIVERING 카드 — 모달이 있으므로 폴백 UI로만 유지 */}
        {currentStatus === "DELIVERING" && !deliveryDone && (
          <View style={dynamicStyles.deliveryCard}>
            <Text style={dynamicStyles.deliveryTitle}>🚁 배달 도착!</Text>
            <Text style={dynamicStyles.deliveryDesc}>
              드론이 목적지에 도착했습니다.{"\n"}
              드론 뒤쪽에 손을 갖다 대거나,{"\n"}
              아래 버튼으로 수령을 확인하세요.
            </Text>
            <TouchableOpacity
              style={dynamicStyles.deliveryBtn}
              onPress={async () => {
                try {
                  await confirmDelivery();
                } catch (e) {
                  console.warn("confirm_delivery 실패", e);
                }
                setDeliveryModalVisible(false);
                deliveryDoneRef.current = true;
                setDeliveryDone(true);
              }}
            >
              <Text style={dynamicStyles.deliveryBtnText}>✅ 받았어요</Text>
            </TouchableOpacity>
          </View>
        )}

        {/* 배달 완료 배너 */}
        {deliveryDone && (
          <View
            style={[dynamicStyles.banner, { backgroundColor: theme.success }]}
          >
            <Text style={dynamicStyles.bannerText}>
              🎉 배달이 완료되었습니다!
            </Text>
          </View>
        )}

        {/* ⑩ 상태 변화 로그 */}
        {statusLog.length > 0 && (
          <View style={dynamicStyles.logCard}>
            <Text style={dynamicStyles.cardTitle}>상태 기록</Text>
            {statusLog.map((log, idx) => (
              <View key={idx} style={dynamicStyles.logRow}>
                <Text style={dynamicStyles.logTime}>{log.time}</Text>
                <Text style={dynamicStyles.logLabel}>
                  {statusEmoji(log.status)} {log.label}
                </Text>
              </View>
            ))}
          </View>
        )}
      </ScrollView>

      {/* ─── 배달 도착 모달 (Alert 대체) ───────────────────
       *  - DELIVERING 진입 시 자동으로 열림
       *  - IR 센서로 RETURNING 전환 시 자동으로 닫히며 완료 처리
       *  - "받았어요" 버튼으로 수동 완료도 가능
       * ─────────────────────────────────────────────────── */}
      <Modal
        visible={deliveryModalVisible}
        transparent
        animationType="fade"
        onRequestClose={() => { }} // 안드로이드 백버튼으로 닫히지 않도록
      >
        <View style={dynamicStyles.modalOverlay}>
          <View style={dynamicStyles.modalCard}>
            <Text style={dynamicStyles.modalTitle}>🚁 드론 도착!</Text>
            <Text style={dynamicStyles.modalDesc}>
              드론 뒤에 손을 갖다 대면{"\n"}
              자동으로 수령 처리됩니다.{"\n\n"}
              또는 아래 버튼을 눌러주세요.
            </Text>
            <TouchableOpacity
              style={dynamicStyles.modalBtn}
              onPress={async () => {
                try {
                  await confirmDelivery();
                } catch (e) {
                  console.warn("confirm_delivery 실패", e);
                }
                setDeliveryModalVisible(false);
                deliveryDoneRef.current = true;
                setDeliveryDone(true);
              }}
            >
              <Text style={dynamicStyles.modalBtnText}>✅ 받았어요</Text>
            </TouchableOpacity>
          </View>
        </View>
      </Modal>
    </SafeAreaView>
  );
}

// ─────────────────────────────────────────────
// 스타일
// ─────────────────────────────────────────────
const createStyles = (theme: any) =>
  StyleSheet.create({
    container: { flex: 1, backgroundColor: theme.secondaryBackground },
    content: { padding: 20, paddingBottom: 40 },
    title: {
      fontSize: 24,
      fontWeight: "800",
      marginBottom: 16,
      textAlign: "center",
      color: theme.text,
    },

    // 배너
    banner: {
      borderRadius: 10,
      padding: 12,
      marginBottom: 12,
      alignItems: "center",
    },
    bannerText: { color: "#fff", fontWeight: "700", fontSize: 14 },
    bannerSubText: { color: "#fff", fontSize: 12, marginTop: 4, opacity: 0.9 },

    messageBanner: {
      backgroundColor: theme.cardBackground,
      borderRadius: 10,
      padding: 12,
      marginBottom: 12,
      borderLeftWidth: 3,
      borderLeftColor: theme.primary,
    },
    messageText: { fontSize: 13, color: theme.text },

    // ── 타임라인 ──────────────────────────────
    timelineCard: {
      backgroundColor: theme.cardBackground,
      borderRadius: 16,
      padding: 18,
      marginBottom: 14,
      shadowColor: "#000",
      shadowOffset: { width: 0, height: 2 },
      shadowOpacity: 0.06,
      shadowRadius: 8,
      elevation: 3,
    },
    cardTitle: {
      fontSize: 13,
      fontWeight: "700",
      color: theme.icon,
      marginBottom: 16,
      textTransform: "uppercase",
      letterSpacing: 1,
    },
    timelineRow: {
      flexDirection: "row",
      alignItems: "center",
      justifyContent: "space-between",
    },
    timelineStep: { alignItems: "center", flex: 1 },
    timelineDot: {
      width: 38,
      height: 38,
      borderRadius: 19,
      backgroundColor: theme.secondaryBackground,
      alignItems: "center",
      justifyContent: "center",
      marginBottom: 6,
      borderWidth: 1,
      borderColor: theme.border,
    },
    timelineDotText: { fontSize: 16 },
    timelineLabel: {
      fontSize: 10,
      color: theme.icon,
      fontWeight: "600",
      textAlign: "center",
    },
    timelineLine: {
      flex: 0.4,
      height: 2,
      backgroundColor: theme.border,
      marginBottom: 22,
    },

    // ── 경과 / ETA 행 ─────────────────────────
    rowCards: {
      flexDirection: "row",
      marginBottom: 14,
    },
    halfCard: {
      flex: 1,
      backgroundColor: theme.cardBackground,
      borderRadius: 14,
      padding: 16,
      alignItems: "center",
      shadowColor: "#000",
      shadowOffset: { width: 0, height: 2 },
      shadowOpacity: 0.05,
      shadowRadius: 6,
      elevation: 2,
    },
    halfCardLabel: { fontSize: 11, color: theme.icon, marginBottom: 6 },
    halfCardValue: {
      fontSize: 22,
      fontWeight: "900",
      color: theme.text,
    },

    // ── 카메라 ────────────────────────────────
    cameraBox: {
      backgroundColor: theme.cardBackground,
      borderRadius: 16,
      padding: 12,
      marginBottom: 14,
      borderWidth: 1,
      borderColor: theme.border,
    },
    cameraTitleRow: {
      flexDirection: "row",
      alignItems: "center",
      justifyContent: "space-between",
      marginBottom: 8,
    },
    cameraTitle: { fontSize: 13, fontWeight: "800", color: theme.text },
    liveBadge: {
      flexDirection: "row",
      alignItems: "center",
      backgroundColor: "#ff3b30",
      borderRadius: 8,
      paddingHorizontal: 8,
      paddingVertical: 3,
    },
    liveDot: {
      width: 6,
      height: 6,
      borderRadius: 3,
      backgroundColor: "#fff",
      marginRight: 4,
    },
    liveText: { color: "#fff", fontSize: 10, fontWeight: "900" },
    cameraImg: {
      width: "100%",
      height: 200,
      borderRadius: 12,
      backgroundColor: theme.secondaryBackground,
    },
    cameraPlaceholder: {
      width: "100%",
      height: 200,
      borderRadius: 12,
      backgroundColor: theme.secondaryBackground,
      alignItems: "center",
      justifyContent: "center",
    },

    // ── 상태 카드 + 배터리 바 ─────────────────
    infoBox: {
      backgroundColor: theme.cardBackground,
      padding: 20,
      borderRadius: 20,
      marginBottom: 14,
      shadowColor: "#000",
      shadowOffset: { width: 0, height: 2 },
      shadowOpacity: 0.06,
      shadowRadius: 8,
      elevation: 3,
    },
    statusHeader: {
      flexDirection: "row",
      justifyContent: "space-between",
      alignItems: "center",
      marginBottom: 18,
    },
    statusBadge: {
      color: "#fff",
      fontWeight: "700",
      fontSize: 13,
      paddingHorizontal: 12,
      paddingVertical: 5,
      borderRadius: 20,
    },
    tsSmall: { fontSize: 11, color: theme.icon },

    batteryWrapper: {
      flexDirection: "row",
      alignItems: "center",
      gap: 10,
    },
    batteryLabel: { fontSize: 12, color: theme.icon, width: 40 },
    batteryBarBg: {
      flex: 1,
      height: 12,
      backgroundColor: theme.secondaryBackground,
      borderRadius: 6,
      overflow: "hidden",
    },
    batteryBarFill: {
      height: "100%",
      borderRadius: 6,
    },
    batteryPercent: {
      fontSize: 13,
      fontWeight: "700",
      width: 38,
      textAlign: "right",
    },

    // ── 배달 완료 카드 ────────────────────────
    deliveryCard: {
      backgroundColor: theme.cardBackground,
      borderRadius: 16,
      padding: 20,
      marginBottom: 14,
      borderWidth: 2,
      borderColor: theme.primary,
      alignItems: "center",
      shadowColor: theme.primary,
      shadowOffset: { width: 0, height: 4 },
      shadowOpacity: 0.2,
      shadowRadius: 10,
      elevation: 6,
    },
    deliveryTitle: {
      fontSize: 20,
      fontWeight: "900",
      color: theme.text,
      marginBottom: 8,
    },
    deliveryDesc: {
      fontSize: 14,
      color: theme.icon,
      textAlign: "center",
      lineHeight: 22,
      marginBottom: 20,
    },
    deliveryBtn: {
      backgroundColor: theme.primary,
      paddingHorizontal: 36,
      paddingVertical: 14,
      borderRadius: 14,
    },
    deliveryBtnText: { color: "#fff", fontWeight: "800", fontSize: 16 },

    // ── 상태 로그 ─────────────────────────────
    logCard: {
      backgroundColor: theme.cardBackground,
      borderRadius: 16,
      padding: 18,
      marginBottom: 14,
      shadowColor: "#000",
      shadowOffset: { width: 0, height: 2 },
      shadowOpacity: 0.05,
      shadowRadius: 6,
      elevation: 2,
    },
    logRow: {
      flexDirection: "row",
      alignItems: "center",
      paddingVertical: 8,
      borderBottomWidth: 1,
      borderBottomColor: theme.border,
    },
    logTime: {
      fontSize: 11,
      color: theme.icon,
      width: 76,
    },
    logLabel: {
      fontSize: 13,
      color: theme.text,
      fontWeight: "600",
    },

    // 배달 도착 모달
    modalOverlay: {
      flex: 1,
      backgroundColor: "rgba(0,0,0,0.55)",
      justifyContent: "center",
      alignItems: "center",
    },
    modalCard: {
      backgroundColor: theme.card ?? "#fff",
      borderRadius: 20,
      padding: 28,
      width: "82%",
      alignItems: "center",
      shadowColor: "#000",
      shadowOpacity: 0.2,
      shadowRadius: 20,
      elevation: 10,
    },
    modalTitle: {
      fontSize: 22,
      fontWeight: "800",
      color: theme.text,
      marginBottom: 12,
    },
    modalDesc: {
      fontSize: 15,
      color: theme.icon,
      textAlign: "center",
      lineHeight: 24,
      marginBottom: 24,
    },
    modalBtn: {
      backgroundColor: theme.primary,
      borderRadius: 14,
      paddingVertical: 14,
      paddingHorizontal: 48,
    },
    modalBtnText: { color: "#fff", fontWeight: "700", fontSize: 16 },
  });
