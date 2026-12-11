package com.simulator.collision;

import org.springframework.boot.autoconfigure.SpringBootApplication;
import org.springframework.boot.builder.SpringApplicationBuilder;
import org.springframework.context.ConfigurableApplicationContext;

import com.simulator.collision.entity.ElementEntity;
import com.simulator.collision.service.ElementService;
import com.simulator.collision.simulation.ElementMapper;
import com.simulator.collision.simulation.SimulationPanel;

import com.simulator.collision.simulation.World;

@SpringBootApplication
public class CollisionApplication {

	public static void main(String[] args) {
		ConfigurableApplicationContext context = new SpringApplicationBuilder(CollisionApplication.class)
				.headless(false)
				.run(args);
		ElementService elementService = context.getBean(ElementService.class);
		// 建立背景
		World world = new World();
		// 將物體從資料庫中讀出
		for (ElementEntity entity : elementService.findAll()) {
			world.add_element(ElementMapper.toElement(entity));
		}
		System.out.println("從資料庫載入了 " + world.getElements().size() + " 個物體");

		javax.swing.SwingUtilities.invokeLater(() -> {
			javax.swing.JFrame frame = new javax.swing.JFrame("碰撞模擬");
			frame.setDefaultCloseOperation(javax.swing.JFrame.EXIT_ON_CLOSE);
			frame.add(new SimulationPanel(world));
			frame.pack();
			frame.setLocationRelativeTo(null);
			frame.setVisible(true);
		});
		System.out.println(world.now());
	}
}
