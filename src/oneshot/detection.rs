//! `detection` one-shot: read or patch PIR, motion, and AI detection alarm
//! configuration (`sensitivity`, `stay_time`, object `min_size`/`max_size`,
//! and detection / non-detection zones).

use anyhow::{Context, Result};
use bairelay_neolink_core::bc_protocol::{CameraDriver, DetectionPatch};

use super::errors::UsageError;
use super::output::Outcome;

pub async fn run(cam: &dyn CameraDriver, patch_json: Option<&str>) -> Result<Outcome> {
	let config = if let Some(raw) = patch_json {
		let patch: DetectionPatch = serde_json::from_str(raw)
			.map_err(|e| UsageError::new(format!("invalid --patch-json: {e}")))?;
		patch
			.validate()
			.map_err(|e| UsageError::new(format!("invalid detection patch: {e}")))?;
		cam.set_detection_config(&patch)
			.await
			.context("set_detection_config failed")?
	} else {
		cam.get_detection_config()
			.await
			.context("get_detection_config failed")?
	};
	Ok(Outcome::Detection { config })
}

#[cfg(test)]
mod tests {
	use super::*;
	use bairelay_neolink_core::bc_protocol::{
		AiDetectConfig, DetectionConfig, Error, FakeCameraBuilder, MotionConfig, PirConfig,
	};

	fn sample_cfg() -> DetectionConfig {
		DetectionConfig {
			pir: Some(PirConfig {
				enable: true,
				sensitivity: Some(85),
				reduce_false_alarm: Some(false),
				interval: Some(0),
				interval_min: Some(0),
				interval_max: Some(60),
			}),
			motion: Some(MotionConfig {
				enable: true,
				sensitivity: Some(41),
				zone: None,
			}),
			ai: vec![AiDetectConfig {
				ai_type: "people".into(),
				sensitivity: 75,
				stay_time: 0,
				min_size: None,
				max_size: None,
				zone: None,
			}],
		}
	}

	#[tokio::test]
	async fn detection_read_returns_current_config() {
		let fake = FakeCameraBuilder::new()
			.with_detection_config(|| Ok(sample_cfg()))
			.build();
		let out = run(&*fake, None).await.unwrap();
		assert_eq!(
			out,
			Outcome::Detection {
				config: sample_cfg()
			}
		);
		assert!(fake.calls().set_detection_config.lock().unwrap().is_empty());
	}

	#[tokio::test]
	async fn detection_patch_sets_and_returns_updated_config() {
		let fake = FakeCameraBuilder::new()
			.with_detection_config(|| Ok(sample_cfg()))
			.build();
		let out = run(
			&*fake,
			Some(r#"{"pir":{"sensitivity":90},"ai":[{"ai_type":"person","stay_time":0}]}"#),
		)
		.await
		.unwrap();
		assert_eq!(
			out,
			Outcome::Detection {
				config: sample_cfg()
			}
		);
		let calls = fake.calls().set_detection_config.lock().unwrap();
		assert_eq!(calls.len(), 1);
		assert_eq!(calls[0].pir.as_ref().unwrap().sensitivity, Some(90));
	}

	#[tokio::test]
	async fn detection_rejects_bad_json_or_out_of_range_before_camera_call() {
		let fake = FakeCameraBuilder::new().build();
		let err = run(&*fake, Some("{bad")).await.unwrap_err();
		assert!(err.downcast_ref::<UsageError>().is_some());

		let err = run(&*fake, Some(r#"{"motion":{"sensitivity":99}}"#))
			.await
			.unwrap_err();
		assert!(err.downcast_ref::<UsageError>().is_some());
		assert!(fake.calls().set_detection_config.lock().unwrap().is_empty());
	}

	#[tokio::test]
	async fn detection_propagates_camera_errors() {
		let fake = FakeCameraBuilder::new()
			.with_detection_config(|| Err(Error::Other("boom")))
			.build();
		let err = run(&*fake, None).await.unwrap_err();
		assert!(format!("{err:#}").contains("get_detection_config failed"));
	}
}
