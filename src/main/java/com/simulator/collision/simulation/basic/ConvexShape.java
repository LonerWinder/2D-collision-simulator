package com.simulator.collision.simulation.basic;

import com.simulator.collision.simulation.Vector2D;

/**
 * 凸多邊形形狀（矩形、三角形…）
 * getVertices() 回傳「世界座標」下的頂點，順序必須是逆時針（CCW），
 * 這樣每條邊 e = v[i+1] - v[i] 的外法線就是 (e.y, -e.x)。
 */
public interface ConvexShape {
    Vector2D[] getVertices();
}
