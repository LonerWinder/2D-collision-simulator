package com.simulator.collision.simulation;

public record PhysicsConfig(Vector2D gravity, double e, double dt, int maxIterations) {
    // 原本 Constant 的值變成預設值
    public static final PhysicsConfig DEFAULT =
        new PhysicsConfig(Constant.G, Constant.E, Constant.DT, Constant.MAX_ITER);
}