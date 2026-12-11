package com.simulator.collision.repository;

import com.simulator.collision.entity.WorldEntity;
import org.springframework.data.jpa.repository.JpaRepository;

public interface WorldRepository extends JpaRepository<WorldEntity, Long> {
}
