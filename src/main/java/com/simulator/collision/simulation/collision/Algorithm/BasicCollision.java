package com.simulator.collision.simulation.collision.Algorithm;

import com.simulator.collision.simulation.Vector2D;
import com.simulator.collision.simulation.basic.Element;

public abstract class BasicCollision<A extends Element, B extends Element> {

    protected final double restitution;

    protected Vector2D distanceV;

    protected double distance;

    protected Vector2D normalV;

    protected double InvA, InvB;

    protected double InvSum;

    protected double distSq;

    public abstract boolean main(A a, B b);

    public abstract boolean detector(A a, B b);

    public abstract void rollback(A a, B b);

    public abstract void collision(A a, B b);

    public abstract void quantity(A a, B b);

    public abstract Vector2D normal(A a, B b);

    protected BasicCollision(double restitution) { // 新增
        this.restitution = restitution;
    }

    protected void applyFriction(Element a, Element b, Vector2D rA, Vector2D rB, double jn) {
        // ① 接觸點的相對速度 = 平移速度 + 旋轉造成的速度（ω × r）
        double wa = a.getOmega(), wb = b.getOmega();
        Vector2D va = a.getVelocity().add(new Vector2D(-wa * rA.getY(), wa * rA.getX()));
        Vector2D vb = b.getVelocity().add(new Vector2D(-wb * rB.getY(), wb * rB.getX()));
        Vector2D vrel = va.sub(vb);

        // ② 切線方向 t = 相對速度扣掉法向分量（也就是滑動方向）
        Vector2D t = vrel.sub(normalV.mul(vrel.dot(normalV)));
        if (t.dot(t) < 1e-12)
            return; // 沒有在滑動，不需要摩擦
        t = t.nor();

        // ③ 讓滑動停下所需的衝量（和法向衝量的公式一樣，只是 e = 0）
        double invIA = a.getInverseInertia(), invIB = b.getInverseInertia();
        double rat = rA.cross(t), rbt = rB.cross(t);
        double denom = InvA + InvB + rat * rat * invIA + rbt * rbt * invIB;
        double jNeed = -vrel.dot(t) / denom;

        // ④ 靜摩擦還是動摩擦
        double muS = Math.sqrt(a.getStaticFriction() * b.getStaticFriction());
        double muD = Math.sqrt(a.getDynamicFriction() * b.getDynamicFriction());
        double jt;
        if (Math.abs(jNeed) <= muS * jn) {
            jt = jNeed; // 靜摩擦：完全停住
        } else {
            jt = -Math.signum(vrel.dot(t)) * muD * jn; // 動摩擦：與滑動反向
        }

        // ⑤ 套用：Δv = J/m，Δω = (r×J)/I；A 加、B 減（牛頓第三定律）
        Vector2D J = t.mul(jt);
        a.setVelocity(a.getVelocity().add(J.mul(InvA)));
        b.setVelocity(b.getVelocity().sub(J.mul(InvB)));
        a.setOmega(wa + rat * jt * invIA);
        b.setOmega(wb - rbt * jt * invIB);
    }
}