package com.simulator.collision.simulation.collision.Algorithm;

import com.simulator.collision.simulation.Vector2D;
import com.simulator.collision.simulation.basic.Ball;
import com.simulator.collision.simulation.basic.Triangle_R;

/**
 * 球 vs 三角形（可旋轉）
 * 找三角形上離球心最近的點：
 *   球心在外面 → 三條邊（線段）上最近點，距離 < 半徑就碰撞
 *   球心在裡面 → 往「最淺」的那一面推出去
 * 法線方向：由三角形（b）指向球（a）
 */
public class Ball_Triangle extends BasicCollision<Ball, Triangle_R> {

    private static final double CORRECTION_PERCENT = 0.8;
    private static final double SLOP = 0.01;
    private static final double RESTING_THRESHOLD = 0.5;

    private double r; // 球半徑
    private boolean inside; // 球心是否在三角形內（含邊上）
    private double faceSep; // 球心到「最淺面」的帶號距離（裡面為負）
    private Vector2D faceN; // 最淺面的外法線
    private double rx, ry; // 接觸點相對三角形質心的位置

    public Ball_Triangle(double restitution) {
        super(restitution);
    }

    // 主函式
    @Override
    public boolean main(Ball a, Triangle_R b) {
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

    @Override
    public boolean detector(Ball a, Triangle_R b) {
        return inside || distSq < r * r;
    }

    @Override
    public void rollback(Ball a, Triangle_R b) {
        // 在外面：半徑 - 球心到最近點的距離
        // 在裡面：半徑 + 球心到最淺面的距離（faceSep 是負的）
        double depth = inside ? r - faceSep : r - distance;

        double amount = Math.max(depth - SLOP, 0) * CORRECTION_PERCENT / InvSum;
        if (amount <= 0)
            return;

        Vector2D correction = normalV.mul(amount);
        a.setPosition(a.getPosition().add(correction.mul(InvA)));
        b.setPosition(b.getPosition().sub(correction.mul(InvB)));
    }

    @Override
    public void collision(Ball a, Triangle_R b) {
        double w = b.getOmega();
        // 接觸點在三角形上的速度 = 平移速度 + ω × r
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
    public void quantity(Ball a, Triangle_R b) {
        Vector2D c = a.getPosition();
        Vector2D[] v = b.getVertices();

        this.inside = true;
        this.faceSep = -Double.MAX_VALUE;
        double minDistSq = Double.MAX_VALUE;
        Vector2D closest = v[0];

        for (int i = 0; i < 3; i++) {
            Vector2D p1 = v[i], p2 = v[(i + 1) % 3];
            Vector2D n = Polygon_Polygon.faceNormal(v, i);

            // 球心在這條邊外法線方向的帶號距離；任何一條 > 0 就在外面
            double s = n.dot(c.sub(p1));
            if (s > 0)
                inside = false;
            if (s > faceSep) {
                faceSep = s;
                faceN = n;
            }

            // 線段 p1-p2 上離球心最近的點（夾值）
            Vector2D e = p2.sub(p1);
            double t = Math.max(0, Math.min(1, c.sub(p1).dot(e) / e.dot(e)));
            Vector2D q = p1.add(e.mul(t));
            Vector2D d = c.sub(q);
            double dsq = d.dot(d);
            if (dsq < minDistSq) {
                minDistSq = dsq;
                closest = q;
            }
        }

        Vector2D contact;
        if (inside) {
            contact = c.sub(faceN.mul(faceSep)); // 球心投影到最淺面上
            this.distanceV = new Vector2D(0, 0);
            this.distSq = 0;
        } else {
            contact = closest;
            this.distanceV = c.sub(closest); // 最近點 → 球心
            this.distSq = minDistSq;
        }
        Vector2D rc = contact.sub(b.getPosition());
        this.rx = rc.getX();
        this.ry = rc.getY();

        this.r = a.getRadius();
        this.InvA = a.getInverseMass();
        this.InvB = b.getInverseMass();
        this.InvSum = InvA + InvB;
    }

    @Override
    public Vector2D normal(Ball a, Triangle_R b) {
        if (inside)
            return faceN;
        return distanceV.mul(1 / distance);
    }
}
