import React, { createContext, useCallback, useContext, useState } from 'react';

interface OrderContextType {
    hasActiveOrder: boolean;
    setOrderPlaced: () => void;
    clearOrder: () => void;
}

const OrderContext = createContext<OrderContextType>({
    hasActiveOrder: false,
    setOrderPlaced: () => { },
    clearOrder: () => { },
});

export function OrderProvider({ children }: { children: React.ReactNode }) {
    const [hasActiveOrder, setHasActiveOrder] = useState(false);

    const setOrderPlaced = useCallback(() => setHasActiveOrder(true), []);
    const clearOrder = useCallback(() => setHasActiveOrder(false), []);

    return (
        <OrderContext.Provider value={{ hasActiveOrder, setOrderPlaced, clearOrder }}>
            {children}
        </OrderContext.Provider>
    );
}

export const useOrder = () => useContext(OrderContext);
