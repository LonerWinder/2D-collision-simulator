package com.simulator.collision.repository;

import com.simulator.collision.entity.ElementEntity;
import org.springframework.data.jpa.repository.JpaRepository;
import java.util.List;

public interface ElementRepository extends JpaRepository<ElementEntity, Long> {
    List<ElementEntity> findByType(String type); 
}
