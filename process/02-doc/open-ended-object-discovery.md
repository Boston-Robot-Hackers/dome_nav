# Open-Ended Object Discovery for a Mobile Robot

## Proposed Architecture Specification (draft, November 2026)

## 1. Goal

A mobile robot moves through an indoor space and builds a persistent catalogue of the objects it encounters, without a predefined list of object classes. Each catalogued object has a stable 3D position in the map frame, a representative image crop, and an embedding vector that supports later natural-language queries ("where did you see something like a backpack?"). Labels are assigned lazily, at query time, rather than at detection time.

## 2. Working definition of "object"

Because the system is open-ended, it needs a class-agnostic definition of what counts as an object. We adopt an operational one, combining four cues:

1. **Visual coherence** – a region with a closed boundary that contrasts with its surroundings (a "thing", as opposed to "stuff" such as floor, walls, sky).
2. **Geometric separation** – a compact cluster of 3D points that rises off a supporting surface (floor, table, shelf) and has a depth discontinuity at its border.
3. **Temporal persistence** – it is re-observed from multiple viewpoints and stays coherent in shape and position.
4. **Size plausibility** – within a configurable range (initially about 5 cm to 1.5 m in its largest dimension).

A candidate becomes a catalogued object only when cues 2, 3 and 4 are satisfied; cue 1 generates candidates. Motion-based segmentation (the object moves as a unit) is out of scope for v1 but noted as a future refinement.

## 3. Hardware assumptions

- **Camera:** Luxonis OAK-D Lite (Myriad X VPU, stereo depth plus RGB).
- **Onboard computer:** Raspberry Pi 5 running ROS 2 (Jazzy) with Nav2 for localisation and mapping.
- **Offboard compute:** a laptop or server with a GPU, reachable over Wi-Fi. The system must degrade gracefully when this link is down.

## 4. Tiered architecture

Processing is split into three tiers by cost. Each tier passes only a filtered subset to the next, so expensive models run rarely.

### Tier 1 – On camera (OAK-D Lite, every frame)

Responsibilities:

- Stereo depth, aligned to RGB.
- A lightweight detector run through the DepthAI SpatialDetectionNetwork, producing boxes with X/Y/Z in camera coordinates. Preferred: a general-purpose or class-agnostic YOLO variant; class labels from this stage are treated as hints only.
- The DepthAI ObjectTracker node, giving consistent track IDs across frames.
- On-device cropping (ImageManip) so only regions of interest are sent upstream at full resolution.

Outputs (per frame): list of {track_id, bbox, xyz_camera, confidence, hint_label}, plus the cropped RGB and depth patches for new or updated tracks. Full frames are sent at low rate for logging and SAM fallback.

Known limits: Segment Anything, CLIP and open-vocabulary detectors are too heavy for this tier. Performance must be benchmarked with the specific DepthAI version and model blob.

### Tier 2 – Onboard (Raspberry Pi 5, near real time)

Responsibilities:

- **Frame transform:** convert camera-frame positions to the map frame using TF from Nav2 localisation.
- **Support-surface removal:** fit planes (RANSAC) to the depth around each candidate; discard candidates that are mostly planar or are part of the floor or wall.
- **Geometric validation:** check that the candidate protrudes from its support and passes the size filter.
- **Persistence and association:** fuse repeated sightings of the same track, and re-associate tracks that were lost and reacquired, by 3D proximity (initial gate about 30 cm) plus appearance similarity once embeddings exist. Maintain a running average position and covariance.
- **Promotion:** a candidate is promoted to "object" after N sightings (initially 5) from at least two distinct viewpoints (baseline of at least 0.5 m or 30 degrees).
- **Best-view selection:** keep the sharpest, most frontal, least occluded crop per object.
- **Queueing:** send each promoted object's best crop(s) to Tier 3 once, and again only if a significantly better view appears.

Outputs: ROS 2 topics for candidates and objects; a local object store (SQLite) that works without the offboard link.

### Tier 3 – Offboard (GPU host, asynchronous)

Responsibilities:

- **Refined segmentation:** run SAM (or SAM 2 / a fast variant) prompted with the Tier 1 box to get a clean mask; recompute the 3D centroid and extent from the masked depth.
- **Embedding:** compute a CLIP (or SigLIP) image embedding from the masked crop. Optionally also a DINOv2 embedding for instance-level re-identification, which separates "the same mug" from "a similar mug" better than CLIP does.
- **Optional captioning:** a small vision-language model produces a short description, stored as metadata.
- **Fallback discovery:** periodically run class-agnostic SAM over low-rate full frames to find objects the Tier 1 detector missed, and feed them back into Tier 2 as candidates.

Outputs: embeddings, masks and captions written back to the object store.

## 5. Data model

Each object record holds:

- object_id (stable UUID)
- map-frame position (mean and covariance) and approximate 3D extent
- first_seen, last_seen, sighting count, viewpoints
- best crop image(s) and mask
- CLIP embedding; optional DINOv2 embedding
- optional caption and Tier 1 hint labels (non-authoritative)
- status: candidate, confirmed, stale (not re-observed when expected), removed

The store is SQLite on the robot, mirrored to the host. Embeddings are indexed with a vector index (FAISS, or sqlite-vec on the robot).

## 6. Query interface

- **Text query:** embed a text prompt with the CLIP text encoder, rank objects by cosine similarity, return positions and crops. Example: "a red backpack" → ranked list with map coordinates.
- **Image query:** "find things like this," using an image embedding.
- **Spatial query:** "what is in the kitchen?", combining map regions with the object list.
- **Visualisation:** RViz markers for objects, labelled with the top text match from a configurable vocabulary, which can be changed at any time without reprocessing.

## 7. ROS 2 integration

- Nodes: oakd_driver (DepthAI pipeline), candidate_filter, object_tracker_3d, object_store, embedding_client (Pi side), embedding_server (host side), query_service.
- Interfaces: custom messages for Candidate and DiscoveredObject; a service for text and image queries.
- Transport to host: ROS 2 over Wi-Fi with a compressed image transport, or a lightweight HTTP/gRPC bridge if DDS over Wi-Fi proves unreliable.

## 8. Handling change over time

Objects whose expected location is in view but which are not detected for K consecutive visits are marked stale, then removed. A re-detection near a stale object with a matching embedding is treated as the same object having moved.

## 9. Open questions and risks

- Detector recall: a COCO-trained Tier 1 detector will miss unusual objects; the SAM fallback partly offsets this, at the cost of latency.
- Wi-Fi bandwidth and latency for crops; the design sends only best views to limit this.
- Localisation drift corrupting object positions; consider re-anchoring objects after loop closures.
- Small and thin objects (cables, pens) are poorly served by stereo depth on the OAK-D Lite.
- Whether CLIP alone is enough to tell instances apart, or whether DINOv2 is needed from the start.

## 10. Suggested build order

1. Tier 1 pipeline on the OAK-D Lite: depth, spatial detection, tracking; benchmark frame rate.
2. Tier 2 map-frame transform, persistence and promotion, with RViz markers.
3. Object store and logging.
4. Tier 3 CLIP embedding of best crops; text query service.
5. SAM refinement and fallback discovery.
6. Staleness handling and instance re-identification.
