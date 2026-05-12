import { useOrder } from "@/context/OrderContext";
import { sendOrder } from "@/services/api";
import { useRouter } from "expo-router";
import React, { useMemo, useState } from "react";
import {
  Alert,
  Modal,
  SafeAreaView,
  ScrollView,
  StyleSheet,
  Text,
  TouchableOpacity,
  View,
} from "react-native";

import { Colors } from "@/constants/theme";
import { useColorScheme } from "@/hooks/use-color-scheme";

// ─────────────────────────────────────────────
// 드롭다운 옵션
// ─────────────────────────────────────────────
const LOCATION_OPTIONS = [
  "명신관 501",
  "명신관 502",
  "명신관 503",
  "명신관 504",
  "명신관 505",
];

const PRODUCT_OPTIONS = ["물품", "서류", "음료", "간식", "기타"];

// ─────────────────────────────────────────────
// 드롭다운 컴포넌트
// ─────────────────────────────────────────────
interface DropdownProps {
  label: string;
  placeholder: string;
  value: string;
  options: string[];
  onSelect: (v: string) => void;
  theme: any;
}

function Dropdown({
  label,
  placeholder,
  value,
  options,
  onSelect,
  theme,
}: DropdownProps) {
  const [open, setOpen] = useState(false);
  const s = dropStyles(theme);

  return (
    <View style={s.wrapper}>
      <Text style={s.label}>{label}</Text>
      <TouchableOpacity
        style={[s.trigger, open && { borderColor: theme.primary }]}
        onPress={() => setOpen(true)}
        activeOpacity={0.8}
      >
        <Text style={value ? s.triggerValue : s.triggerPlaceholder}>
          {value || placeholder}
        </Text>
        <Text style={s.arrow}>▾</Text>
      </TouchableOpacity>

      {/* 모달 드롭다운 */}
      <Modal transparent animationType="fade" visible={open}>
        <TouchableOpacity
          style={s.overlay}
          activeOpacity={1}
          onPress={() => setOpen(false)}
        >
          <View style={s.sheet}>
            <Text style={s.sheetTitle}>{label} 선택</Text>
            {options.map((opt) => (
              <TouchableOpacity
                key={opt}
                style={[
                  s.option,
                  opt === value && { backgroundColor: theme.primary + "22" },
                ]}
                onPress={() => {
                  onSelect(opt);
                  setOpen(false);
                }}
              >
                <Text
                  style={[
                    s.optionText,
                    opt === value && {
                      color: theme.primary,
                      fontWeight: "800",
                    },
                  ]}
                >
                  {opt}
                </Text>
                {opt === value && (
                  <Text style={{ color: theme.primary, fontSize: 16 }}>✓</Text>
                )}
              </TouchableOpacity>
            ))}
          </View>
        </TouchableOpacity>
      </Modal>
    </View>
  );
}

const dropStyles = (theme: any) =>
  StyleSheet.create({
    wrapper: { marginBottom: 20 },
    label: {
      fontSize: 13,
      fontWeight: "700",
      color: theme.icon,
      marginBottom: 8,
      textTransform: "uppercase",
      letterSpacing: 0.5,
    },
    trigger: {
      flexDirection: "row",
      alignItems: "center",
      justifyContent: "space-between",
      borderWidth: 1.5,
      borderColor: theme.border,
      borderRadius: 12,
      padding: 14,
      backgroundColor: theme.background,
    },
    triggerValue: { fontSize: 15, color: theme.text, fontWeight: "600" },
    triggerPlaceholder: { fontSize: 15, color: theme.icon },
    arrow: { fontSize: 16, color: theme.icon },

    overlay: {
      flex: 1,
      backgroundColor: "rgba(0,0,0,0.45)",
      justifyContent: "flex-end",
    },
    sheet: {
      backgroundColor: theme.cardBackground,
      borderTopLeftRadius: 20,
      borderTopRightRadius: 20,
      padding: 20,
      paddingBottom: 36,
    },
    sheetTitle: {
      fontSize: 16,
      fontWeight: "800",
      color: theme.text,
      marginBottom: 16,
      textAlign: "center",
    },
    option: {
      flexDirection: "row",
      alignItems: "center",
      justifyContent: "space-between",
      paddingVertical: 14,
      paddingHorizontal: 12,
      borderRadius: 10,
      marginBottom: 4,
    },
    optionText: { fontSize: 16, color: theme.text },
  });

// ─────────────────────────────────────────────
// 메인 화면
// ─────────────────────────────────────────────
export default function OrderScreen() {
  const router = useRouter();
  const { setOrderPlaced } = useOrder();
  const colorScheme = useColorScheme();
  const theme = Colors[colorScheme ?? "light"];

  const [selectedProduct, setSelectedProduct] = useState("");
  const [from, setFrom] = useState("");   // 출발지
  const [to, setTo] = useState("");       // 도착지
  const [selectedTime, setSelectedTime] = useState<number | null>(null);
  const [isOrdering, setIsOrdering] = useState(false);

  const timeOptions = useMemo(() => [0, 10, 20, 30], []);
  const renderTimeLabel = (m: number) => (m === 0 ? "지금 바로" : `${m}분 뒤`);

  const dynamicStyles = createStyles(theme);

  const handleSubmit = async () => {
    if (!selectedProduct) {
      Alert.alert("알림", "물품을 선택해주세요.");
      return;
    }
    if (!from) {
      Alert.alert("알림", "출발지를 선택해주세요.");
      return;
    }
    if (!to) {
      Alert.alert("알림", "도착지를 선택해주세요.");
      return;
    }
    if (from === to) {
      Alert.alert("알림", "출발지와 도착지가 같습니다.");
      return;
    }
    if (selectedTime == null) {
      Alert.alert("알림", "도착 예정 시간을 선택해주세요.");
      return;
    }

    setIsOrdering(true);
    try {
      // location 필드에 "출발지 → 도착지" 형태로 전달
      await sendOrder(selectedProduct, `${from} → ${to}`, {
        etaMinutes: selectedTime,
      });

      setOrderPlaced();
      Alert.alert(
        "주문 접수 완료",
        `[${selectedProduct}]\n${from} → ${to}\n배송 현황 탭으로 이동합니다.`,
        [
          {
            text: "확인",
            onPress: () => {
              router.push("/tracking");
              setSelectedProduct("");
              setFrom("");
              setTo("");
              setSelectedTime(null);
            },
          },
        ]
      );
    } catch {
      Alert.alert(
        "주문 실패",
        "서버와 연결할 수 없습니다.\n(PC 서버가 켜져 있는지 확인해주세요)"
      );
    } finally {
      setIsOrdering(false);
    }
  };

  return (
    <SafeAreaView style={dynamicStyles.container}>
      <ScrollView
        contentContainerStyle={dynamicStyles.scrollContent}
        keyboardShouldPersistTaps="handled"
      >
        {/* 헤더 */}
        <View style={dynamicStyles.headerArea}>
          <Text style={dynamicStyles.headerEmoji}>🚁</Text>
          <Text style={dynamicStyles.headerTitle}>드론 배송 주문</Text>
          <Text style={dynamicStyles.headerSub}>
            출발지와 도착지를 선택하고{"\n"}배송을 시작하세요
          </Text>
        </View>

        {/* ① 물품 선택 */}
        <View style={dynamicStyles.card}>
          <Dropdown
            label="물품"
            placeholder="배송할 물품을 선택하세요"
            value={selectedProduct}
            options={PRODUCT_OPTIONS}
            onSelect={setSelectedProduct}
            theme={theme}
          />

          {/* ② 출발지 */}
          <Dropdown
            label="출발지"
            placeholder="출발 장소를 선택하세요"
            value={from}
            options={LOCATION_OPTIONS}
            onSelect={setFrom}
            theme={theme}
          />

          {/* 화살표 구분선 */}
          <View style={dynamicStyles.arrowRow}>
            <View style={dynamicStyles.arrowLine} />
            <Text style={dynamicStyles.arrowIcon}>↓</Text>
            <View style={dynamicStyles.arrowLine} />
          </View>

          {/* ③ 도착지 */}
          <Dropdown
            label="도착지"
            placeholder="도착 장소를 선택하세요"
            value={to}
            options={LOCATION_OPTIONS}
            onSelect={setTo}
            theme={theme}
          />
        </View>

        {/* ④ 도착 예정 시간 */}
        <View style={dynamicStyles.card}>
          <Text style={dynamicStyles.sectionTitle}>도착 예정 시간 선택</Text>
          <View style={dynamicStyles.timeButtonsContainer}>
            {timeOptions.map((minutes) => (
              <TouchableOpacity
                key={minutes}
                style={[
                  dynamicStyles.timeButton,
                  selectedTime === minutes && dynamicStyles.timeButtonSelected,
                ]}
                onPress={() => setSelectedTime(minutes)}
              >
                <Text
                  style={[
                    dynamicStyles.timeButtonText,
                    selectedTime === minutes &&
                      dynamicStyles.timeButtonTextSelected,
                  ]}
                >
                  {renderTimeLabel(minutes)}
                </Text>
              </TouchableOpacity>
            ))}
          </View>
        </View>

        {/* ⑤ 요약 프리뷰 */}
        {selectedProduct && from && to && selectedTime != null && (
          <View style={dynamicStyles.summaryCard}>
            <Text style={dynamicStyles.summaryTitle}>주문 요약</Text>
            <Text style={dynamicStyles.summaryRow}>
              📦 <Text style={dynamicStyles.summaryVal}>{selectedProduct}</Text>
            </Text>
            <Text style={dynamicStyles.summaryRow}>
              📍{" "}
              <Text style={dynamicStyles.summaryVal}>
                {from} → {to}
              </Text>
            </Text>
            <Text style={dynamicStyles.summaryRow}>
              ⏱ <Text style={dynamicStyles.summaryVal}>{renderTimeLabel(selectedTime)}</Text>
            </Text>
          </View>
        )}

        {/* ⑥ 주문 버튼 */}
        <TouchableOpacity
          style={[
            dynamicStyles.submitButton,
            isOrdering && { backgroundColor: theme.icon },
          ]}
          onPress={handleSubmit}
          disabled={isOrdering}
        >
          <Text style={dynamicStyles.submitButtonText}>
            {isOrdering ? "주문 처리 중..." : "🚀 배송 주문하기"}
          </Text>
        </TouchableOpacity>
      </ScrollView>
    </SafeAreaView>
  );
}

// ─────────────────────────────────────────────
// 스타일
// ─────────────────────────────────────────────
const createStyles = (theme: any) =>
  StyleSheet.create({
    container: { flex: 1, backgroundColor: theme.secondaryBackground },
    scrollContent: { padding: 20, paddingBottom: 40 },

    headerArea: {
      alignItems: "center",
      marginBottom: 24,
      paddingTop: 8,
    },
    headerEmoji: { fontSize: 52, marginBottom: 8 },
    headerTitle: {
      fontSize: 22,
      fontWeight: "900",
      color: theme.text,
      marginBottom: 6,
    },
    headerSub: {
      fontSize: 14,
      color: theme.icon,
      textAlign: "center",
      lineHeight: 20,
    },

    card: {
      backgroundColor: theme.cardBackground,
      borderRadius: 16,
      padding: 20,
      marginBottom: 16,
      shadowColor: "#000",
      shadowOffset: { width: 0, height: 2 },
      shadowOpacity: 0.06,
      shadowRadius: 8,
      elevation: 3,
    },
    sectionTitle: {
      fontSize: 14,
      fontWeight: "700",
      color: theme.icon,
      marginBottom: 16,
      textTransform: "uppercase",
      letterSpacing: 0.5,
    },

    arrowRow: {
      flexDirection: "row",
      alignItems: "center",
      marginBottom: 20,
    },
    arrowLine: { flex: 1, height: 1, backgroundColor: theme.border },
    arrowIcon: {
      fontSize: 18,
      color: theme.primary,
      marginHorizontal: 10,
      fontWeight: "900",
    },

    timeButtonsContainer: {
      flexDirection: "row",
      justifyContent: "space-between",
      flexWrap: "wrap",
      gap: 10,
    },
    timeButton: {
      borderWidth: 1.5,
      borderColor: theme.border,
      borderRadius: 10,
      paddingVertical: 12,
      minWidth: "22%",
      alignItems: "center",
      backgroundColor: theme.background,
      flex: 1,
    },
    timeButtonSelected: {
      backgroundColor: theme.primary,
      borderColor: theme.primary,
    },
    timeButtonText: { fontSize: 13, color: theme.text, fontWeight: "600" },
    timeButtonTextSelected: { color: "#fff", fontWeight: "800" },

    summaryCard: {
      backgroundColor: theme.cardBackground,
      borderRadius: 14,
      padding: 16,
      marginBottom: 16,
      borderLeftWidth: 4,
      borderLeftColor: theme.primary,
    },
    summaryTitle: {
      fontSize: 13,
      fontWeight: "700",
      color: theme.icon,
      marginBottom: 10,
      textTransform: "uppercase",
    },
    summaryRow: { fontSize: 14, color: theme.text, marginBottom: 6 },
    summaryVal: { fontWeight: "700", color: theme.text },

    submitButton: {
      backgroundColor: theme.primary,
      padding: 18,
      borderRadius: 14,
      alignItems: "center",
      shadowColor: theme.primary,
      shadowOffset: { width: 0, height: 4 },
      shadowOpacity: 0.3,
      shadowRadius: 10,
      elevation: 6,
    },
    submitButtonText: { color: "#fff", fontSize: 17, fontWeight: "800" },
  });
