package com.simulator.collision.simulation.collision.Algorithm;

import com.simulator.collision.simulation.Vector2D;
import com.simulator.collision.simulation.basic.Ball;
import com.simulator.collision.simulation.basic.Rectangle;

public class Ball_Rectangle extends BasicCollision<Ball, Rectangle> {

    /** 每次修正重疊量的比例（0.2 ~ 0.8，1.0 = 一次推到剛好接觸） */
    private static final double CORRECTION_PERCENT = 0.8;
    /** 允許的微小重疊，避免靜止接觸時來回抖動 */
    private static final double SLOP = 0.01;
    /** 相對速度低於此值時不反彈，讓球能靜止在矩形上 */
    private static final double RESTING_THRESHOLD = 0.5;

    private double r; // 球半徑
    private double cos, sin; // 矩形角度的 cos / sin
    private double lx, ly; // 球心在矩形局部座標的位置
    private double hw, hh; // 矩形半寬、半高
    private boolean inside; // 球心是否在矩形內（含邊上）
    private double rx, ry; // 最近點在矩形局部座標的位置

    public Ball_Rectangle(double restitution) {
        super(restitution);
    }

    // 主函式
    @Override
    public boolean main(Ball a, Rectangle b) {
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
    public boolean detector(Ball a, Rectangle b) {
        // 球心在矩形內，或球心到最近點的距離小於半徑
        return inside || distSq < r * r;
    }

    @Override
    public void rollback(Ball a, Rectangle b) {
        // 穿透深度
        // 在外面：半徑 - 球心到最近點的距離
        // 在裡面：半徑 + 球心到最近那一面的距離（要多推這段才能出去）
        double depth = inside
                ? r + Math.min(hw - Math.abs(lx), hh - Math.abs(ly))
                : r - distance;

        double amount = Math.max(depth - SLOP, 0) * CORRECTION_PERCENT / InvSum;
        if (amount <= 0)
            return;

        Vector2D correction = normalV.mul(amount);
        a.setPosition(a.getPosition().add(correction.mul(InvA)));
        b.setPosition(b.getPosition().sub(correction.mul(InvB)));
    }

    @Override
    public void collision(Ball a, Rectangle b) {
        double w = b.getOmega();
        // 接觸點在矩形上的速度 = 平移速度 + ω × r
        Vector2D vB = b.getVelocity().add(new Vector2D(-w * ry, w * rx));

        double relative = a.getVelocity().sub(vB).dot(normalV);
        if (relative >= 0)
            return;

        double e = (-relative < RESTING_THRESHOLD) ? 0 : restitution;

        double invI = b.getInverseInertia();
        double rCrossN = rx * normalV.getY() - ry * normalV.getX();
        double denom = InvA + InvB + rCrossN * rCrossN * invI;

        double jMag = -(1 + e) * relative / denom;
        Vector2D j = normalV.mul(jMag);
        a.setVelocity(a.getVelocity().add(j.mul(InvA)));
        b.setVelocity(b.getVelocity().sub(j.mul(InvB)));
        b.setOmega(w - rCrossN * jMag * invI);
        
        Vector2D rBall = normalV.mul(-r); // 球心 → 接觸點
        applyFriction(a, b, rBall, new Vector2D(rx, ry), jMag);
    }

    @Override
    public void quantity(Ball a, Rectangle b) {
        Vector2D d = a.getPosition().sub(b.getPosition()); // 矩形中心 → 球心（只在這裡用）
        this.cos = Math.cos(b.getAngle());
        this.sin = Math.sin(b.getAngle());

        // 轉到矩形局部座標
        this.lx = d.getX() * cos + d.getY() * sin;
        this.ly = -d.getX() * sin + d.getY() * cos;

        this.hw = b.getWidth() / 2;
        this.hh = b.getHeight() / 2;

        // 最近點（夾值）
        double cx = Math.max(-hw, Math.min(hw, lx)); // 「 | 」為矩形的邊界： -hw | lx | hw
        double cy = Math.max(-hh, Math.min(hh, ly)); // 「 | 」為矩形的邊界： -hh | ly | hh

        // 最近點 → 球心（局部座標）
        double nx = lx - cx, ny = ly - cy;
        // 如果球心在矩形內：cx = lx, cy = ly，則 nx = 0, ny = 0。
        this.inside = (nx == 0 && ny == 0);

        // 轉回世界座標：distanceV 是「最近點 → 球心」
        this.distanceV = new Vector2D(nx * cos - ny * sin, nx * sin + ny * cos);
        this.distSq = nx * nx + ny * ny;
        this.rx = cx * cos - cy * sin;
        this.ry = cx * sin + cy * cos;

        this.r = a.getRadius();
        this.InvA = a.getInverseMass();
        this.InvB = b.getInverseMass();
        this.InvSum = InvA + InvB;
    }

    @Override
    public Vector2D normal(Ball a, Rectangle b) {
        // 在外面：最近點 → 球心（面碰撞、角碰撞都適用）
        if (!inside)
            return distanceV.mul(1 / distance);

        // 在裡面：往最近的那一面推，符號為 0 時預設正方向
        double nx = 0, ny = 0;
        if (hw - Math.abs(lx) < hh - Math.abs(ly))
            nx = (lx >= 0) ? 1 : -1;
        else
            ny = (ly >= 0) ? 1 : -1;

        return new Vector2D(nx * cos - ny * sin, nx * sin + ny * cos);
    }
}