package com.simulator.collision.controller;

import java.util.List;

import org.springframework.http.HttpStatus;
import org.springframework.web.bind.annotation.*;

import com.simulator.collision.entity.ElementEntity;
import com.simulator.collision.service.ElementService;

@RestController
@RequestMapping("/elements")
public class ElementController {
    private final ElementService elementService;

    public ElementController(ElementService elementService) {
        this.elementService = elementService;
    }

    @GetMapping
    public List<ElementEntity> getElements(@RequestParam(name = "type", required = false) String type) {
        if (type == null) {
            return elementService.findAll();
        }
        return elementService.findByType(type);
    }

    @GetMapping("/{id}")
    public ElementEntity getElementById(@PathVariable("id") Long id) {
        return elementService.findById(id);
    }

    @PostMapping
    @ResponseStatus(HttpStatus.CREATED)
    public ElementEntity createElement(@RequestBody ElementEntity element) {
        return elementService.create(element);
    }

    @PutMapping("/{id}")
    public ElementEntity update(@PathVariable("id") Long id, @RequestBody ElementEntity element) {
        return elementService.update(id, element);
    }

    @DeleteMapping("/{id}")
    @ResponseStatus(HttpStatus.NO_CONTENT) // 回 204，沒有內容
    public void delete(@PathVariable("id") Long id) {
        elementService.delete(id);
    }
}
