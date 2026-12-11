package com.simulator.collision.simulation;

import java.util.ArrayList;
import java.util.List;

import com.simulator.collision.simulation.basic.Element;
import com.simulator.collision.simulation.collision.CollisionDetector;
import com.simulator.collision.simulation.basic.AABB;

public class World {
    private final List<Element> elements = new ArrayList<>();

    private final PhysicsConfig config;
    private final CollisionDetector detector; // 每個世界自己一個

    public World() {
        this(PhysicsConfig.DEFAULT);
    }

    public World(PhysicsConfig config) {
        this.config = config;
        this.detector = new CollisionDetector(config.e());
    }

    // time step for simulation
    private int time = 0;

    public void add_element(Element e) {
        elements.add(e);
    }

    public int now() {
        return this.time;
    }

    public void step() {
        for (Element element : elements) {
            if (element.getInverseMass() != 0) {
                element.accelerate(config.gravity(), 0, config.dt());
                element.move(config.dt());
            }
        }

        int n = elements.size();
        AABB[] boxes = new AABB[n];

        for (int it = 0; it < config.maxIterations(); it++) {
            // 每一輪都要重算 AABB，因為上一輪的位置修正會移動物體
            for (int i = 0; i < n; i++) {
                boxes[i] = elements.get(i).getAABB();
            }

            boolean any = false;
            for (int i = 0; i < n; i++) {
                for (int j = i + 1; j < n; j++) {
                    if (boxes[i].overlaps(boxes[j])) {
                        any |= detector.detect(elements.get(i), elements.get(j));
                    }
                }
            }
            if (!any)
                break; // 這一輪完全沒有碰撞，就提早結束
        }

        time++;
    }

    public List<Element> getElements() {
        return elements;
    }

    public PhysicsConfig getConfig() {
        return config;
    }
}
