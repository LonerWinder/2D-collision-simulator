package com.simulator.collision.service;

import java.util.List;

import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;
import org.springframework.http.HttpStatus;
import org.springframework.web.server.ResponseStatusException;

import com.simulator.collision.entity.WorldEntity;
import com.simulator.collision.repository.WorldRepository;

@Service
public class WorldService {
    private final WorldRepository worldRepository;

    public WorldService(WorldRepository worldRepository) {
        this.worldRepository = worldRepository;
    }

    private void validateWorld(WorldEntity world) {
        if (world.getName() == null || world.getName().isBlank()) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "Invalid name：name is required.");
        }
        if (world.getTimeStep() <= 0) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST,
                    "Invalid time step：time step must be a positive number.");
        }
        if (world.getE() < 0 || world.getE() > 1) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST,
                    "Invalid restitution coefficient：must be between 0 and 1.");
        }
        if (world.getMaxIterations() <= 0) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST,
                    "Invalid max iterations：must be a positive integer.");
        }
    }

    @Transactional(readOnly = true)
    public List<WorldEntity> findAll() {
        return worldRepository.findAll();
    }

    @Transactional(readOnly = true)
    public WorldEntity findById(Long id) {
        return worldRepository.findById(id)
                .orElseThrow(() -> new ResponseStatusException(HttpStatus.NOT_FOUND, "World not found： id = " + id));
    }

    @Transactional
    public WorldEntity create(WorldEntity world) {
        validateWorld(world);
        world.setId(null);
        return worldRepository.save(world);
    }

    @Transactional
    public WorldEntity update(Long id, WorldEntity world) {
        validateWorld(world);
        WorldEntity existingWorld = worldRepository.findById(id)
                .orElseThrow(() -> new ResponseStatusException(HttpStatus.NOT_FOUND, "World not found： id = " + id));
        existingWorld.setTimeStep(world.getTimeStep());
        existingWorld.setE(world.getE());
        existingWorld.setMaxIterations(world.getMaxIterations());
        existingWorld.setGravityX(world.getGravityX());
        existingWorld.setGravityY(world.getGravityY());
        existingWorld.setName(world.getName());
        return worldRepository.save(existingWorld);
    }

    @Transactional
    public void delete(Long id) {
        if (!worldRepository.existsById(id)) {
            throw new ResponseStatusException(HttpStatus.NOT_FOUND, "World not found： id = " + id);
        }
        worldRepository.deleteById(id);
    }
}
