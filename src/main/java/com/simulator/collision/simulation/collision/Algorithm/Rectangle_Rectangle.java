package com.simulator.collision.simulation.collision.Algorithm;

import com.simulator.collision.simulation.Vector2D;
import com.simulator.collision.simulation.basic.Rectangle;

/**
 * 矩形 vs 矩形（可旋轉，OBB）
 * 偵測：SAT（分離軸定理），兩個矩形各 2 條軸，共 4 條
 * 接觸點：參考面 / 入射邊 裁切（clipping），得到 1~2 個接觸點
 * 法線方向沿用 Ball_Rectangle 的慣例：由 b 指向 a
 */
public class Rectangle_Rectangle extends BasicCollision<Rectangle, Rectangle> {

    private static final double CORRECTION_PERCENT = 0.8;
    private static final double SLOP = 0.01;
    private static final double RESTING_THRESHOLD = 0.5;
    private static final double EPS = 1e-9;

    // 兩個矩形的局部軸（世界座標下的單位向量）與半寬、半高
    private final Vector2D[] axA = new Vector2D[2], axB = new Vector2D[2];
    private final double[] extA = new double[2], extB = new double[2];

    private boolean overlapping; // SAT 結果
    private double depth; // 最小重疊量（穿透深度）
    private boolean refIsA; // 最小重疊軸屬於 A 還是 B
    private int refAxis; // 哪一條軸（0 = 寬方向, 1 = 高方向）

    // 接觸點 與 接觸點相對兩個質心的力臂（在 rollback 前算好）
    private final Vector2D[] rA = new Vector2D[2], rB = new Vector2D[2];
    private int contactCount;

    public Rectangle_Rectangle(double restitution) {
        super(restitution);
    }

    // 主函式
    @Override
    public boolean main(Rectangle a, Rectangle b) {
        quantity(a, b);

        if (InvSum <= 0)
            return false;
        if (!detector(a, b))
            return false;

        normalV = normal(a, b);
        findContacts(a, b);
        if (contactCount == 0)
            return false;
        if (contactCount == 2) {
            rA[0] = rA[0].add(rA[1]).mul(0.5);
            rB[0] = rB[0].add(rB[1]).mul(0.5);
            contactCount = 1;
        }

        rollback(a, b);
        collision(a, b);
        return true;
    }

    @Override
    public boolean detector(Rectangle a, Rectangle b) {
        return overlapping;
    }

    @Override
    public void rollback(Rectangle a, Rectangle b) {
        double amount = Math.max(depth - SLOP, 0) * CORRECTION_PERCENT / InvSum;
        if (amount <= 0)
            return;

        Vector2D correction = normalV.mul(amount);
        a.setPosition(a.getPosition().add(correction.mul(InvA)));
        b.setPosition(b.getPosition().sub(correction.mul(InvB)));
    }

    @Override
    public void collision(Rectangle a, Rectangle b) {
        double invIA = a.getInverseInertia(), invIB = b.getInverseInertia();
        Vector2D va = a.getVelocity(), vb = b.getVelocity();
        double wa = a.getOmega(), wb = b.getOmega();

        // 先用「碰撞前」的速度算出每個接觸點的衝量，再一起套用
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
            double raxn = cross(ra, normalV), rbxn = cross(rb, normalV);
            double denom = InvA + InvB + raxn * raxn * invIA + rbxn * rbxn * invIB;

            jm[i] = -(1 + e) * relative / denom / contactCount;
        }

        for (int i = 0; i < contactCount; i++) {
            if (jm[i] == 0)
                continue;
            Vector2D j = normalV.mul(jm[i]);
            a.setVelocity(a.getVelocity().add(j.mul(InvA)));
            b.setVelocity(b.getVelocity().sub(j.mul(InvB)));
            a.setOmega(a.getOmega() + cross(rA[i], normalV) * jm[i] * invIA);
            b.setOmega(b.getOmega() - cross(rB[i], normalV) * jm[i] * invIB);
        }
        for (int i = 0; i < contactCount; i++) {
            if (jm[i] > 0)
                applyFriction(a, b, rA[i], rB[i], jm[i]);
        }
    }

    @Override
    public void quantity(Rectangle a, Rectangle b) {
        this.distanceV = a.getPosition().sub(b.getPosition()); // B 中心 → A 中心
        setAxes(a, axA, extA);
        setAxes(b, axB, extB);

        this.InvA = a.getInverseMass();
        this.InvB = b.getInverseMass();
        this.InvSum = InvA + InvB;

        // SAT：只要有一條軸分得開，就沒有碰撞
        depth = Double.MAX_VALUE;
        overlapping = true;
        for (int i = 0; i < 2; i++)
            if (!testAxis(axA[i], true, i)) {
                overlapping = false;
                return;
            }
        for (int i = 0; i < 2; i++)
            if (!testAxis(axB[i], false, i)) {
                overlapping = false;
                return;
            }
    }

    @Override
    public Vector2D normal(Rectangle a, Rectangle b) {
        Vector2D n = (refIsA ? axA : axB)[refAxis];
        // 確保方向是 b → a
        return (distanceV.dot(n) < 0) ? n.mul(-1) : n;
    }

    // ---------------- 工具 ----------------

    /** 把矩形投影到軸 u 上，回傳是否重疊，並記錄最小重疊軸 */
    private boolean testAxis(Vector2D u, boolean fromA, int index) {
        double pa = extA[0] * Math.abs(axA[0].dot(u)) + extA[1] * Math.abs(axA[1].dot(u));
        double pb = extB[0] * Math.abs(axB[0].dot(u)) + extB[1] * Math.abs(axB[1].dot(u));
        double overlap = pa + pb - Math.abs(distanceV.dot(u));
        if (overlap <= 0)
            return false;
        if (overlap < depth) {
            depth = overlap;
            refIsA = fromA;
            refAxis = index;
        }
        return true;
    }

    /** 參考面 / 入射邊裁切，求接觸點 */
    private void findContacts(Rectangle a, Rectangle b) {
        contactCount = 0;
        Rectangle ref = refIsA ? a : b, inc = refIsA ? b : a;
        Vector2D[] rAx = refIsA ? axA : axB, iAx = refIsA ? axB : axA;
        double[] rExt = refIsA ? extA : extB, iExt = refIsA ? extB : extA;

        // 參考面外法線：朝向另一個矩形
        Vector2D nRef = refIsA ? normalV.mul(-1) : normalV;
        int k = refAxis, t = 1 - refAxis;
        Vector2D faceCenter = ref.getPosition().add(nRef.mul(rExt[k]));
        Vector2D tangent = rAx[t];
        double faceHalf = rExt[t];

        // 入射邊：入射矩形上，外法線與 nRef 最「反向」的那條邊
        double d0 = iAx[0].dot(nRef), d1 = iAx[1].dot(nRef);
        int ik = (Math.abs(d0) > Math.abs(d1)) ? 0 : 1;
        double dk = (ik == 0) ? d0 : d1;
        Vector2D edgeN = iAx[ik].mul(dk > 0 ? -1 : 1);
        Vector2D edgeCenter = inc.getPosition().add(edgeN.mul(iExt[ik]));
        Vector2D half = iAx[1 - ik].mul(iExt[1 - ik]);
        Vector2D v1 = edgeCenter.add(half), v2 = edgeCenter.sub(half);

        // 把入射邊夾在參考面兩端之間：p(s) = v1 + (v2 - v1) s
        double c = tangent.dot(faceCenter);
        double t1 = tangent.dot(v1) - c, t2 = tangent.dot(v2) - c;
        double s0 = 0, s1 = 1, dt = t2 - t1;
        if (Math.abs(dt) < EPS) {
            if (t1 < -faceHalf || t1 > faceHalf)
                return;
        } else {
            double sa = (-faceHalf - t1) / dt, sb = (faceHalf - t1) / dt;
            s0 = Math.max(s0, Math.min(sa, sb));
            s1 = Math.min(s1, Math.max(sa, sb));
            if (s0 > s1)
                return;
        }
        Vector2D e = v2.sub(v1);
        Vector2D p1 = v1.add(e.mul(s0)), p2 = v1.add(e.mul(s1));

        // 只保留穿進參考面「後方」的點
        double fc = nRef.dot(faceCenter);
        addContact(p1, nRef.dot(p1) - fc, a, b);
        if (s1 - s0 > EPS)
            addContact(p2, nRef.dot(p2) - fc, a, b);
    }

    private void addContact(Vector2D p, double separation, Rectangle a, Rectangle b) {
        if (separation > 0)
            return;
        rA[contactCount] = p.sub(a.getPosition());
        rB[contactCount] = p.sub(b.getPosition());
        contactCount++;
    }

    private static void setAxes(Rectangle r, Vector2D[] ax, double[] ext) {
        double c = Math.cos(r.getAngle()), s = Math.sin(r.getAngle());
        ax[0] = new Vector2D(c, s); // 局部 x 軸（寬）
        ax[1] = new Vector2D(-s, c); // 局部 y 軸（高）
        ext[0] = r.getWidth() / 2;
        ext[1] = r.getHeight() / 2;
    }

    private static double cross(Vector2D r, Vector2D n) {
        return r.getX() * n.getY() - r.getY() * n.getX();
    }
}