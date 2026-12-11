package com.simulator.collision.controller;

import org.springframework.http.HttpStatus;
import org.springframework.web.bind.annotation.*;

import com.simulator.collision.entity.WorldEntity;
import com.simulator.collision.service.WorldService;

@RestController
@RequestMapping("/worlds")
public class WorldController {
    private final WorldService worldService;

    public WorldController(WorldService worldService) {
        this.worldService = worldService;
    }

    @GetMapping
    public Iterable<WorldEntity> getAllWorlds() {
        return worldService.findAll();
    }

    @GetMapping("/{id}")
    public WorldEntity getWorldById(@PathVariable("id") Long id) {
        return worldService.findById(id);
    }

    @PostMapping
    @ResponseStatus(HttpStatus.CREATED)
    public WorldEntity createWorld(@RequestBody WorldEntity world) {
        return worldService.create(world);
    }

    @PutMapping("/{id}")
    public WorldEntity update(@PathVariable("id") Long id, @RequestBody WorldEntity world) {
        return worldService.update(id, world);
    }

    @DeleteMapping("/{id}")
    @ResponseStatus(HttpStatus.NO_CONTENT) // 回 204，沒有內容
    public void delete(@PathVariable("id") Long id) {
        worldService.delete(id);
    }
}
