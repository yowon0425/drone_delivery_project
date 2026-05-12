// app/(tabs)/explore.tsx
// 탭바에서 숨겨진 진단 화면 — DroneStatus 전체 필드를 실시간 표시
import { DroneStatus, fetchDroneStatus, fetchHealth } from '@/services/api';
import { useFocusEffect } from 'expo-router';
import React, { useCallback, useState } from 'react';
import { SafeAreaView, ScrollView, StyleSheet, Text, TouchableOpacity, View } from 'react-native';

import { Colors } from '@/constants/theme';
import { useColorScheme } from '@/hooks/use-color-scheme';

type Row = { label: string; value: string; warn?: boolean };

function buildRows(d: DroneStatus | null, serverOk: boolean | null): Row[] {
  const rows: Row[] = [];

  // 서버 연결
  rows.push({
    label: '서버 응답',
    value: serverOk === null ? '확인 중...' : serverOk ? '✅ 정상' : '❌ 응답 없음',
    warn: serverOk === false,
  });

  if (!d) return rows;

  // 핵심 상태
  rows.push({ label: 'status', value: d.status, warn: d.status === 'ERROR' });
  rows.push({ label: 'battery', value: `${d.battery}%`, warn: d.battery < 20 });

  // 위치
  rows.push({ label: 'location.x', value: `${d.current_location.x.toFixed(1)}` });
  rows.push({ label: 'location.y', value: `${d.current_location.y.toFixed(1)}` });

  // ETA
  rows.push({ label: 'eta', value: d.eta || '(없음)' });

  // optional
  if (d.mission_id != null)
    rows.push({ label: 'mission_id', value: d.mission_id });
  if (d.message != null)
    rows.push({ label: 'message', value: d.message });
  if (d.updated_at_ms != null)
    rows.push({ label: 'updated_at', value: new Date(d.updated_at_ms).toLocaleTimeString() });

  return rows;
}

export default function ExploreScreen() {
  const [droneStatus, setDroneStatus] = useState<DroneStatus | null>(null);
  const [serverOk, setServerOk] = useState<boolean | null>(null);
  const [lastUpdated, setLastUpdated] = useState<string>('');
  const [polling, setPolling] = useState(true);

  const colorScheme = useColorScheme();
  const theme = Colors[colorScheme ?? 'light'];
  const dynamicStyles = createStyles(theme);

  useFocusEffect(
    useCallback(() => {
      if (!polling) return;
      let isActive = true;

      const poll = async () => {
        const [status, health] = await Promise.all([
          fetchDroneStatus(),
          fetchHealth(),
        ]);
        if (!isActive) return;
        setDroneStatus(status);
        setServerOk(health !== null ? !!health.ok : status !== null);
        setLastUpdated(new Date().toLocaleTimeString());
      };

      poll();
      const interval = setInterval(poll, 2000);
      return () => {
        isActive = false;
        clearInterval(interval);
      };
    }, [polling])
  );

  const rows = buildRows(droneStatus, serverOk);

  return (
    <SafeAreaView style={dynamicStyles.container}>
      <View style={dynamicStyles.header}>
        <Text style={dynamicStyles.title}>🛰️ 텔레메트리 진단</Text>
        <TouchableOpacity
          onPress={() => setPolling(p => !p)}
          style={[dynamicStyles.toggleBtn, { backgroundColor: polling ? theme.success : theme.error }]}
        >
          <Text style={dynamicStyles.toggleText}>{polling ? '● LIVE' : '■ 중지'}</Text>
        </TouchableOpacity>
      </View>

      <Text style={dynamicStyles.ts}>
        {lastUpdated ? `업데이트: ${lastUpdated}` : '서버 연결 중...'}
      </Text>

      <ScrollView contentContainerStyle={dynamicStyles.scroll}>
        {rows.map((row, i) => (
          <View key={i} style={[dynamicStyles.row, row.warn && dynamicStyles.rowWarn]}>
            <Text style={dynamicStyles.rowLabel}>{row.label}</Text>
            <Text style={[dynamicStyles.rowValue, row.warn && { color: theme.error }]}>{row.value}</Text>
          </View>
        ))}

        {rows.length <= 1 && (
          <Text style={dynamicStyles.empty}>데이터 없음 — 서버가 켜져 있는지 확인하세요.</Text>
        )}
      </ScrollView>
    </SafeAreaView>
  );
}

const createStyles = (theme: any) => StyleSheet.create({
  container: { flex: 1, backgroundColor: theme.secondaryBackground },
  header: { flexDirection: 'row', justifyContent: 'space-between', alignItems: 'center', paddingHorizontal: 20, paddingTop: 16, paddingBottom: 4 },
  title: { fontSize: 20, fontWeight: '800', color: theme.text },
  toggleBtn: { paddingHorizontal: 14, paddingVertical: 6, borderRadius: 20 },
  toggleText: { color: '#fff', fontWeight: '700', fontSize: 13 },
  ts: { fontSize: 12, color: theme.icon, paddingHorizontal: 20, marginBottom: 10 },
  scroll: { paddingHorizontal: 16, paddingBottom: 40 },
  empty: { textAlign: 'center', marginTop: 60, color: theme.icon, fontSize: 15 },
  row: {
    flexDirection: 'row',
    justifyContent: 'space-between',
    alignItems: 'center',
    backgroundColor: theme.cardBackground,
    borderRadius: 10,
    paddingHorizontal: 16,
    paddingVertical: 12,
    marginBottom: 8,
  },
  rowWarn: { borderLeftWidth: 3, borderLeftColor: theme.error },
  rowLabel: { fontSize: 13, color: theme.icon, flex: 1, fontFamily: 'monospace' },
  rowValue: { fontSize: 14, fontWeight: '700', color: theme.text, textAlign: 'right', flex: 1 },
});