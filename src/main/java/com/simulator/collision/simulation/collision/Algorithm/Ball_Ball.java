package com.simulator.collision.simulation.collision.Algorithm;

import com.simulator.collision.simulation.Vector2D;
import com.simulator.collision.simulation.basic.Ball;

public class Ball_Ball extends BasicCollision<Ball, Ball> {

    /** 視為「兩球重合」的距離門檻 */
    private static final double EPS = 1e-9;
    /** 每次修正重疊量的比例（0.2 ~ 0.8，1.0 = 一次推到剛好接觸） */
    private static final double CORRECTION_PERCENT = 0.8;
    /** 允許的微小重疊，避免靜止接觸時來回抖動（單位依你的世界座標調整） */
    private static final double SLOP = 0.01;
    /** 相對速度低於此值時不反彈，讓疊在一起的球能靜止（單位依你的世界座標調整） */
    private static final double RESTING_THRESHOLD = 0.5;

    private double R;

    public Ball_Ball(double restitution) {
        super(restitution);
    }

    // 主函式
    @Override
    public boolean main(Ball a, Ball b) {
        quantity(a, b);

        if (InvSum <= 0)
            return false;
        if (!detector(a, b))
            return false;

        distance = Math.sqrt(distSq);
        normalV = normal(a, b);

        rollback(a, b);
        collision(a, b);
        return true;
    }

    // 碰撞偵測
    @Override
    public boolean detector(Ball a, Ball b) {
        // 如果質心距離小於兩者半徑和，代表已經發生碰撞。
        return distanceV.dot(distanceV) < R * R;
    }

    @Override
    public void rollback(Ball a, Ball b) {
        double depth = R - distance; // 計算兩者重疊了多少
        // 檢查重疊量是不是少於 SLOP
        // 並順手除 InvSum 為接下來分配 rollback 比例做準備
        double amount = Math.max(depth - SLOP, 0) * CORRECTION_PERCENT / InvSum;
        if (amount <= 0)
            return;
        // 計算要 rollback 的向量
        Vector2D correction = normalV.mul(amount);
        // rollback
        a.setPosition(a.getPosition().add(correction.mul(InvA)));
        b.setPosition(b.getPosition().sub(correction.mul(InvB)));
    }

    @Override
    public void collision(Ball a, Ball b) {
        // n 由 b 指向 a；relative >= 0 代表正在分離或相對靜止
        double relative = a.getVelocity().sub(b.getVelocity()).dot(normalV);
        if (relative >= 0)
            return;

        // 低速接觸不反彈，避免靜止堆疊時無限微彈
        double e = (-relative < RESTING_THRESHOLD) ? 0 : restitution;

        double jMag = -(1 + e) * relative / InvSum;
        Vector2D j = normalV.mul(jMag);
        a.setVelocity(a.getVelocity().add(j.mul(InvA)));
        b.setVelocity(b.getVelocity().sub(j.mul(InvB)));
        applyFriction(a, b,
                normalV.mul(-a.getRadius()), // A 球心 → 接觸點
                normalV.mul(b.getRadius()), // B 球心 → 接觸點
                jMag);
    }

    @Override
    public void quantity(Ball a, Ball b) {
        this.distanceV = a.getPosition().sub(b.getPosition());
        this.distSq = distanceV.dot(distanceV);
        this.R = a.getRadius() + b.getRadius();
        this.InvA = a.getInverseMass();
        this.InvB = b.getInverseMass();
        this.InvSum = InvA + InvB;
    }

    @Override
    public Vector2D normal(Ball a, Ball b) {
        return (distance > EPS) ? distanceV.mul(1 / distance) : new Vector2D(1, 0);
    }
}