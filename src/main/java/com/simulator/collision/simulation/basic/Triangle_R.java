package com.simulator.collision.simulation.basic;

import com.simulator.collision.simulation.Vector2D;

public class Triangle_R extends Element implements ConvexShape {
    protected double width = 1;
    protected double height = 1;
    protected double max_box;

    public Triangle_R(double length) {
        this.width = length;
        this.height = length;
        this.quantity();
    }

    public Triangle_R(double width, double height) {
        this.width = width;
        this.height = height;
        this.quantity();
    }

    public void quantity() {
        this.area = this.width * this.height * 0.5;

        if (this.density == 0) {
            this.mass = 0;
            this.InverseMass = 0;
        } else {
            this.mass = this.density * this.area;
            this.InverseMass = 1 / this.mass;
        }

        this.Inertia = (this.mass * (this.width * this.width + this.height * this.height)) / 18;
        double GB = 4 * this.width * this.width + this.height * this.height;
        double GC = this.width * this.width + 4 * this.height * this.height;
        this.max_box = Math.sqrt(Math.max(GC, GB)) / 3;
    }

    public AABB getAABB() {
        double x = this.position.getX(), y = this.position.getY();
        return new AABB(x - max_box, y - max_box, x + max_box, y + max_box);
    }

    /**
     * 三個頂點（世界座標，逆時針）
     * position 是質心 G；局部座標中底邊沿 +x、高沿 +y：
     *   A = (-b/3, -h/3)  直角頂點
     *   B = (2b/3, -h/3)  底邊另一端
     *   C = (-b/3, 2h/3)  高的頂端
     */
    @Override
    public Vector2D[] getVertices() {
        double c = Math.cos(this.angle), s = Math.sin(this.angle);
        double[][] local = {
                { -width / 3, -height / 3 },
                { 2 * width / 3, -height / 3 },
                { -width / 3, 2 * height / 3 } };
        Vector2D[] v = new Vector2D[3];
        for (int i = 0; i < 3; i++) {
            double lx = local[i][0], ly = local[i][1];
            v[i] = position.add(new Vector2D(lx * c - ly * s, lx * s + ly * c));
        }
        return v;
    }

    public double getwidth() {
        return width;
    }

    public double getHeight() {
        return height;
    }

}
