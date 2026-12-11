package com.simulator.collision.service;

import java.util.List;
import java.util.Set;

import org.springframework.stereotype.Service;
import org.springframework.transaction.annotation.Transactional;
import org.springframework.http.HttpStatus;
import org.springframework.web.server.ResponseStatusException;

import com.simulator.collision.entity.ElementEntity;
import com.simulator.collision.repository.ElementRepository;

@Service
public class ElementService {
    private final ElementRepository elementRepository;
    private static final Set<String> VALID_TYPES = Set.of("BALL", "RECTANGLE", "TRIANGLE");

    private void validateElement(ElementEntity e) {
        if (e.getType() == null || !VALID_TYPES.contains(e.getType())) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "Invalid type：" + e.getType());
        }
        if (e.getDensity() < 0) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "Invalid Density：Density must be positive.");
        }
        if (e.getStaticFriction() < 0 || e.getDynamicFriction() < 0) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "Invalid Friction：must be non-negative.");
        }
        if (e.getType().equals("BALL")) {
            if (e.getRadius() == null || e.getRadius() <= 0) {
                throw new ResponseStatusException(HttpStatus.BAD_REQUEST,
                        "Invalid Size：Ball must have a positive radius.");
            }
            e.setHeight(null);
            e.setWidth(null);
        } else if (e.getType().equals("RECTANGLE")) {
            if (e.getWidth() == null || e.getWidth() <= 0 || e.getHeight() == null || e.getHeight() <= 0) {
                throw new ResponseStatusException(HttpStatus.BAD_REQUEST,
                        "Invalid Size：Rectangle must have positive width and height.");
            }
            e.setRadius(null);
        } else if (e.getType().equals("TRIANGLE")) {
            if (e.getWidth() == null || e.getWidth() <= 0 || e.getHeight() == null || e.getHeight() <= 0) {
                throw new ResponseStatusException(HttpStatus.BAD_REQUEST,
                        "Invalid Size：Triangle must have positive width and height.");
            }
            e.setRadius(null);
        }
    }

    // 建構子注入：Spring 會自動把 ElementRepository 的實作傳進來
    public ElementService(ElementRepository elementRepository) {
        this.elementRepository = elementRepository;
    }

    @Transactional(readOnly = true)
    public List<ElementEntity> findAll() {
        return elementRepository.findAll();
    }

    @Transactional(readOnly = true)
    public List<ElementEntity> findByType(String type) {
        if (type == null || !VALID_TYPES.contains(type)) {
            throw new ResponseStatusException(HttpStatus.BAD_REQUEST, "Invalid type：" + type);
        }
        return elementRepository.findByType(type); // 合法但沒資料 → 回傳 []
    }

    @Transactional(readOnly = true)
    public ElementEntity findById(Long id) {
        return elementRepository.findById(id)
                .orElseThrow(() -> new ResponseStatusException(HttpStatus.NOT_FOUND, "Element not found： id = " + id));
    }

    @Transactional
    public ElementEntity create(ElementEntity element) {
        validateElement(element);
        element.setId(null);
        return elementRepository.save(element);
    }

    // 修改
    @Transactional
    public ElementEntity update(Long id, ElementEntity newData) {
        validateElement(newData);
        ElementEntity old = findById(id);
        old.setType(newData.getType());
        old.setPosX(newData.getPosX());
        old.setPosY(newData.getPosY());
        old.setVelX(newData.getVelX());
        old.setVelY(newData.getVelY());
        old.setAngle(newData.getAngle());
        old.setOmega(newData.getOmega());
        old.setDensity(newData.getDensity());
        old.setStaticFriction(newData.getStaticFriction());
        old.setDynamicFriction(newData.getDynamicFriction());
        old.setRadius(newData.getRadius());
        old.setWidth(newData.getWidth());
        old.setHeight(newData.getHeight());
        return elementRepository.save(old);
    }

    @Transactional
    public void delete(Long id) {
        if (!elementRepository.existsById(id)) {
            throw new ResponseStatusException(HttpStatus.NOT_FOUND, "Element not found： id = " + id);
        }
        elementRepository.deleteById(id);
    }
}
