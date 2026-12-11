package com.simulator.collision.simulation.collision.Algorithm;

import com.simulator.collision.simulation.Vector2D;
import com.simulator.collision.simulation.basic.ConvexShape;
import com.simulator.collision.simulation.basic.Element;

/**
 * 凸多邊形 vs 凸多邊形（三角形-三角形、三角形-矩形…）
 * 偵測：SAT（分離軸定理），每個多邊形的每條邊外法線都是候選分離軸
 * 接觸點：參考面 / 入射邊 裁切（clipping），得到 1~2 個接觸點
 * 法線方向沿用其他演算法的慣例：由 b 指向 a
 */
public class Polygon_Polygon<A extends Element & ConvexShape, B extends Element & ConvexShape>
        extends BasicCollision<A, B> {

    private static final double CORRECTION_PERCENT = 0.8;
    private static final double SLOP = 0.01;
    private static final double RESTING_THRESHOLD = 0.5;
    private static final double EPS = 1e-9;

    private Vector2D[] vA, vB; // 兩個多邊形的頂點（世界座標，逆時針）

    private boolean overlapping; // SAT 結果
    private double depth; // 穿透深度
    private boolean refIsA; // 參考面屬於 A 還是 B
    private int refFace; // 參考面是第幾條邊（v[i] → v[i+1]）

    private final Vector2D[] rA = new Vector2D[2], rB = new Vector2D[2];
    private int contactCount;

    public Polygon_Polygon(double restitution) {
        super(restitution);
    }

    // 主函式
    @Override
    public boolean main(A a, B b) {
        quantity(a, b);

        if (InvSum <= 0)
            return false;
        if (!detector(a, b))
            return false;

        normalV = normal(a, b);
        findContacts(a, b);
        if (contactCount == 0)
            return false;
        if (contactCount == 2) { // 兩點取中點，和 Rectangle_Rectangle 一樣
            rA[0] = rA[0].add(rA[1]).mul(0.5);
            rB[0] = rB[0].add(rB[1]).mul(0.5);
            contactCount = 1;
        }

        rollback(a, b);
        collision(a, b);
        return true;
    }

    @Override
    public boolean detector(A a, B b) {
        return overlapping;
    }

    @Override
    public void rollback(A a, B b) {
        double amount = Math.max(depth - SLOP, 0) * CORRECTION_PERCENT / InvSum;
        if (amount <= 0)
            return;

        Vector2D correction = normalV.mul(amount);
        a.setPosition(a.getPosition().add(correction.mul(InvA)));
        b.setPosition(b.getPosition().sub(correction.mul(InvB)));
    }

    @Override
    public void collision(A a, B b) {
        double invIA = a.getInverseInertia(), invIB = b.getInverseInertia();
        Vector2D va = a.getVelocity(), vb = b.getVelocity();
        double wa = a.getOmega(), wb = b.getOmega();

        double[] jm = new double[2];
        for (int i = 0; i < contactCount; i++) {
            Vector2D ra = rA[i], rb = rB[i];
            // 接觸點速度 = 平移速度 + ω × r
            Vector2D vAp = va.add(new Vector2D(-wa * ra.getY(), wa * ra.getX()));
            Vector2D vBp = vb.add(new Vector2D(-wb * rb.getY(), wb * rb.getX()));

            double relative = vAp.sub(vBp).dot(normalV);
            if (relative >= 0)
                continue;

            double e = (-relative < RESTING_THRESHOLD) ? 0 : restitution;
            double raxn = ra.cross(normalV), rbxn = rb.cross(normalV);
            double denom = InvA + InvB + raxn * raxn * invIA + rbxn * rbxn * invIB;

            jm[i] = -(1 + e) * relative / denom / contactCount;
        }

        for (int i = 0; i < contactCount; i++) {
            if (jm[i] == 0)
                continue;
            Vector2D j = normalV.mul(jm[i]);
            a.setVelocity(a.getVelocity().add(j.mul(InvA)));
            b.setVelocity(b.getVelocity().sub(j.mul(InvB)));
            a.setOmega(a.getOmega() + rA[i].cross(normalV) * jm[i] * invIA);
            b.setOmega(b.getOmega() - rB[i].cross(normalV) * jm[i] * invIB);
        }
        for (int i = 0; i < contactCount; i++) {
            if (jm[i] > 0)
                applyFriction(a, b, rA[i], rB[i], jm[i]);
        }
    }

    @Override
    public void quantity(A a, B b) {
        this.vA = a.getVertices();
        this.vB = b.getVertices();
        this.distanceV = a.getPosition().sub(b.getPosition()); // B 中心 → A 中心

        this.InvA = a.getInverseMass();
        this.InvB = b.getInverseMass();
        this.InvSum = InvA + InvB;

        // SAT：分別在 A 的邊和 B 的邊上找「最大分離量」
        // 分離量 > 0 代表找到分離軸 → 沒有碰撞
        double[] sa = maxSeparation(vA, vB);
        if (sa[0] >= 0) {
            overlapping = false;
            return;
        }
        double[] sb = maxSeparation(vB, vA);
        if (sb[0] >= 0) {
            overlapping = false;
            return;
        }
        overlapping = true;

        // 選分離量較大（穿透較淺）的那一面當參考面；稍微偏好 A，避免兩邊相近時來回跳
        refIsA = !(sb[0] > 0.98 * sa[0] + 0.001);
        refFace = (int) (refIsA ? sa[1] : sb[1]);
        depth = -(refIsA ? sa[0] : sb[0]);
    }

    @Override
    public Vector2D normal(A a, B b) {
        Vector2D nRef = faceNormal(refIsA ? vA : vB, refFace);
        // 參考面外法線朝向另一個多邊形；統一成 b → a
        return refIsA ? nRef.mul(-1) : nRef;
    }

    // ---------------- 工具 ----------------

    /**
     * 對 P 的每條邊：把 Q 的所有頂點投影到該邊外法線上，取最深的那一點的距離。
     * 回傳 {所有邊中最大的分離量, 那條邊的索引}
     */
    private static double[] maxSeparation(Vector2D[] P, Vector2D[] Q) {
        double best = -Double.MAX_VALUE;
        int bestIdx = 0;
        for (int i = 0; i < P.length; i++) {
            Vector2D n = faceNormal(P, i);
            double minProj = Double.MAX_VALUE;
            for (Vector2D q : Q)
                minProj = Math.min(minProj, n.dot(q.sub(P[i])));
            if (minProj > best) {
                best = minProj;
                bestIdx = i;
            }
        }
        return new double[] { best, bestIdx };
    }

    /** 逆時針多邊形第 i 條邊的外法線（單位向量） */
    static Vector2D faceNormal(Vector2D[] v, int i) {
        Vector2D e = v[(i + 1) % v.length].sub(v[i]);
        return new Vector2D(e.getY(), -e.getX()).nor();
    }

    /** 參考面 / 入射邊裁切，求接觸點 */
    private void findContacts(A a, B b) {
        contactCount = 0;
        Vector2D[] ref = refIsA ? vA : vB, inc = refIsA ? vB : vA;
        Vector2D nRef = faceNormal(ref, refFace);
        Vector2D r1 = ref[refFace], r2 = ref[(refFace + 1) % ref.length];

        // 入射邊：入射多邊形上，外法線與 nRef 最「反向」的那條邊
        int ie = 0;
        double minDot = Double.MAX_VALUE;
        for (int i = 0; i < inc.length; i++) {
            double d = faceNormal(inc, i).dot(nRef);
            if (d < minDot) {
                minDot = d;
                ie = i;
            }
        }
        Vector2D v1 = inc[ie], v2 = inc[(ie + 1) % inc.length];

        // 把入射邊夾在參考面兩端之間：p(s) = v1 + (v2 - v1) s
        Vector2D tangent = r2.sub(r1).nor();
        double lo = tangent.dot(r1), hi = tangent.dot(r2);
        double t1 = tangent.dot(v1), t2 = tangent.dot(v2);
        double s0 = 0, s1 = 1, dt = t2 - t1;
        if (Math.abs(dt) < EPS) {
            if (t1 < lo || t1 > hi)
                return;
        } else {
            double sa = (lo - t1) / dt, sb = (hi - t1) / dt;
            s0 = Math.max(s0, Math.min(sa, sb));
            s1 = Math.min(s1, Math.max(sa, sb));
            if (s0 > s1)
                return;
        }
        Vector2D e = v2.sub(v1);
        Vector2D p1 = v1.add(e.mul(s0)), p2 = v1.add(e.mul(s1));

        // 只保留穿進參考面「後方」的點
        double fc = nRef.dot(r1);
        addContact(p1, nRef.dot(p1) - fc, a, b);
        if (s1 - s0 > EPS)
            addContact(p2, nRef.dot(p2) - fc, a, b);
    }

    private void addContact(Vector2D p, double separation, A a, B b) {
        if (separation > 0)
            return;
        rA[contactCount] = p.sub(a.getPosition());
        rB[contactCount] = p.sub(b.getPosition());
        contactCount++;
    }
}
