import { Tabs } from 'expo-router';
import React from 'react';
import { Platform } from 'react-native';
import { HapticTab } from '@/components/haptic-tab';
import { IconSymbol } from '@/components/ui/icon-symbol';

export default function TabLayout() {
  return (
    <Tabs
      screenOptions={{
        headerShown: false,
        tabBarButton: HapticTab,
        tabBarStyle: Platform.select({
          ios: { position: 'absolute' },
          default: {},
        }),
      }}>

      {/* 1. 홈 (주문 화면) */}
      <Tabs.Screen
        name="index"
        options={{
          title: '주문하기',
          tabBarIcon: ({ color }) => <IconSymbol size={28} name="cart.fill" color={color} />,
        }}
      />

      {/* 2. 관제 (배송 조회 화면) - 새로 추가! */}
      <Tabs.Screen
        name="tracking"
        options={{
          title: '배송조회',
          tabBarIcon: ({ color }) => <IconSymbol size={28} name="map.fill" color={color} />,
        }}
      />

      {/* (기존 explore는 숨기거나 삭제해도 됨) */}
      <Tabs.Screen
        name="explore"
        options={{
          href: null, // 탭바에서 숨김 처리 (필요하면 삭제)
        }}
      />
    </Tabs>
  );
}