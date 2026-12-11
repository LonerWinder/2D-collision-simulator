package com.simulator.collision.simulation.basic;

public class AABB {
    public final double minX, minY, maxX, maxY;

    public AABB(double minX, double minY, double maxX, double maxY) {
        this.minX = minX;
        this.minY = minY;
        this.maxX = maxX;
        this.maxY = maxY;
    }

    // 兩個框有沒有重疊：x 方向和 y 方向都要重疊
    public boolean overlaps(AABB other) {
        return this.minX <= other.maxX && other.minX <= this.maxX
                && this.minY <= other.maxY && other.minY <= this.maxY;
    }
}
