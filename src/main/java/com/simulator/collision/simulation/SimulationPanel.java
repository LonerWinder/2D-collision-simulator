package com.simulator.collision.simulation;

import java.awt.*;
import java.awt.geom.AffineTransform;
import javax.swing.*;

import com.simulator.collision.simulation.basic.Ball;
import com.simulator.collision.simulation.basic.Element;
import com.simulator.collision.simulation.basic.Rectangle;
import com.simulator.collision.simulation.basic.Triangle_R;

public class SimulationPanel extends JPanel {
    private final World world;
    private static final double SCALE = 40; // 1 單位 = 40 像素

    public SimulationPanel(World world) {
        this.world = world;
        setPreferredSize(new Dimension(800, 600));
        setBackground(Color.WHITE);
        // 每 16 毫秒：更新一次數據，再重畫（大約對應你的 DT = 0.016）
        new Timer((int) Math.round(world.getConfig().dt() * 1000), e -> {
            world.step();
            repaint();
        }).start();
    }

    // 世界座標（y 往上）轉成螢幕座標（y 往下），原點放在畫面中央
    private int sx(double x) {
        return (int) (getWidth() / 2 + x * SCALE);
    }

    private int sy(double y) {
        return (int) (getHeight() / 2 - y * SCALE);
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

        for (Element e : world.getElements()) {
            Vector2D p = e.getPosition();
            switch (e) {
                case Ball b -> {
                    int cx = sx(p.getX()), cy = sy(p.getY());
                    int r = (int) (b.getRadius() * SCALE);
                    g2.setColor(new Color(70, 130, 220));
                    g2.fillOval(sx(p.getX()) - r, sy(p.getY()) - r, 2 * r, 2 * r);
                    double a = b.getAngle();
                    int ex = sx(p.getX() + b.getRadius() * Math.cos(a));
                    int ey = sy(p.getY() + b.getRadius() * Math.sin(a));
                    g2.setColor(Color.WHITE);
                    g2.setStroke(new BasicStroke(2));
                    g2.drawLine(cx, cy, ex, ey);
                    g2.setStroke(new BasicStroke(1));
                    break;
                }
                case Rectangle rect -> {
                    int w = (int) (rect.getWidth() * SCALE);
                    int h = (int) (rect.getHeight() * SCALE);
                    AffineTransform old = g2.getTransform();
                    g2.translate(sx(p.getX()), sy(p.getY()));
                    g2.rotate(-rect.getAngle()); // 螢幕 y 軸相反，所以角度取負
                    g2.setColor(new Color(220, 120, 60));
                    g2.fillRect(-w / 2, -h / 2, w, h);
                    g2.setTransform(old);
                }
                case Triangle_R tri -> {
                    Vector2D[] v = tri.getVertices();
                    int[] xs = new int[3], ys = new int[3];
                    for (int i = 0; i < 3; i++) {
                        xs[i] = sx(v[i].getX());
                        ys[i] = sy(v[i].getY());
                    }
                    g2.setColor(new Color(90, 170, 90));
                    g2.fillPolygon(xs, ys, 3);
                }
                default -> {
                    // 還沒寫畫法的形狀先不畫
                }
            }
        }
        g2.setColor(Color.BLACK);
        g2.drawString("frame: " + world.now(), 10, 20);
    }
}