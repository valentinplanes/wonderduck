//! Decode class scores and corner coordinates from an object detection model.

use anyhow::{Result, ensure};
use uyvy::Letterbox;

const CLASSES: usize = 80;
const CANDIDATES: usize = 8400;
const MAX_DETECTIONS: usize = 300;

#[derive(Debug, Clone, PartialEq)]
pub struct Object {
    pub class: usize,
    pub score: f32,
    pub bounds: [f32; 4],
}

pub fn decode(
    scores: &[f32],
    boxes: &[f32],
    fit: Letterbox,
    width: usize,
    height: usize,
    threshold: f32,
) -> Result<Vec<Object>> {
    ensure!(
        scores.len() == CLASSES * CANDIDATES,
        "invalid class score tensor"
    );
    ensure!(boxes.len() == 4 * CANDIDATES, "invalid box tensor");
    ensure!(
        fit.scale.is_finite() && fit.scale > 0.0 && fit.pad_x.is_finite()
            && fit.pad_y.is_finite() && width > 0 && height > 0,
        "invalid frame geometry"
    );
    // Scores are class-major: contiguous reads avoid a strided 80-class reduction
    // for every anchor. These arrays use 42 KB on the stack, with no per-class allocation.
    let mut best_scores = [f32::NEG_INFINITY; CANDIDATES];
    let mut best_classes = [0u8; CANDIDATES];
    for (class, class_scores) in scores.as_chunks::<CANDIDATES>().0.iter().enumerate() {
        for ((best_score, best_class), &score) in best_scores
            .iter_mut()
            .zip(best_classes.iter_mut())
            .zip(class_scores)
        {
            // Strict comparison preserves the lowest class on ties, including signed zero.
            let replace = score.is_finite() && score > *best_score;
            *best_score = if replace { score } else { *best_score };
            *best_class = if replace { class as u8 } else { *best_class };
        }
    }
    let mut found = Vec::new();
    for index in 0..CANDIDATES {
        if best_scores[index] < threshold {
            continue;
        }
        let mut bounds: [f32; 4] = std::array::from_fn(|axis| boxes[axis * CANDIDATES + index]);
        if bounds.iter().any(|value| !value.is_finite()) {
            continue;
        }
        for (axis, bound) in bounds.iter_mut().enumerate() {
            let (pad, limit) = if axis % 2 == 0 {
                (fit.pad_x, width)
            } else {
                (fit.pad_y, height)
            };
            *bound = ((*bound - pad) / fit.scale).clamp(0.0, limit as f32);
        }
        if bounds[2] <= bounds[0] || bounds[3] <= bounds[1] {
            continue;
        }
        found.push(Object {
            class: best_classes[index] as usize,
            score: best_scores[index],
            bounds,
        });
    }
    found.sort_unstable_by(|a, b| b.score.total_cmp(&a.score));
    found.truncate(MAX_DETECTIONS);
    Ok(found)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drops_invalid_predictions_and_clips_finite_boxes_to_the_frame() {
        let fit = Letterbox { scale: 2.0, pad_x: 4.0, pad_y: 6.0 };
        let mut scores = vec![0.0; CLASSES * CANDIDATES];
        let mut boxes = vec![0.0; 4 * CANDIDATES];
        for (index, bounds) in [
            [0.0, 2.0, 220.0, 180.0],
            [f32::NEG_INFINITY, 6.0, 40.0, 50.0],
            [4.0, 6.0, f32::INFINITY, 50.0],
            [4.0, f32::NAN, 40.0, 50.0],
        ].into_iter().enumerate() {
            scores[2 * CANDIDATES + index] = 0.9;
            for (axis, value) in bounds.into_iter().enumerate() {
                boxes[axis * CANDIDATES + index] = value;
            }
        }
        let found = decode(&scores, &boxes, fit, 100, 80, 0.5).unwrap();
        assert_eq!(found, [Object { class: 2, score: 0.9, bounds: [0.0, 0.0, 100.0, 80.0] }]);
    }
}
