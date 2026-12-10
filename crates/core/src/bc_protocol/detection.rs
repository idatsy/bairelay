//! Detection alarm configuration over Baichuan:
//!
//! - **PIR sensor** (`cmd 212` GET / `cmd 213` SET, `<rfAlarmCfg>`): enable,
//!   sensitivity (`1..=100`, wire `<sensiValue> = 101 - app`), reduce false
//!   alarm, and interval.
//! - **Motion detection** (`cmd 46` GET / `cmd 47` SET, `<MD>`): enable,
//!   sensitivity (`1..=50`, wire `<sensInfoNew><sensitivityDefault> = 51 - app`),
//!   and detection/non-detection zone grid (`<scope><valueTable>`).
//! - **Smart / AI detection** (`cmd 299` GET `<AiCfg>` for `<detectType>`,
//!   `cmd 342` GET / `cmd 343` SET `<AiDetectCfg>`): per-type sensitivity
//!   (`0..=100`), alarm delay (`<stayTime>`, `0..=8` s), object min/max size
//!   fractions (`<minTargetWidth>`, `<minTargetHeight>`, `<maxTargetWidth>`,
//!   `<maxTargetHeight>` serialized in Reolink's 6-decimal 2-digit-exponent
//!   scientific notation), and AI zone bitmap (`<area>`).
//!
//! All setters perform a lossless read-modify-write so firmware-specific
//! sibling elements (schedules, flags, unknown tags) are preserved verbatim.

use std::fmt::Write as _;

use base64::{engine::general_purpose::STANDARD as B64, Engine as _};
use quick_xml::events::Event as XmlEvent;
use quick_xml::Reader;
use serde::{Deserialize, Serialize};

use super::{BcCamera, Error, Result};
use crate::bc::{model::*, xml::*};

#[cfg(test)]
use crate::bc_protocol::connection::mock::{
	reply_200_empty, reply_200_raw_xml, reply_200_xml, reply_err_code, MockConnection,
};

/// Canonical AI types probed when `cmd 299` (`GetAiCfg`) is unavailable or
/// returns no `<detectType>` list.
pub const CANONICAL_AI_TYPES: [&str; 5] = ["people", "vehicle", "dog_cat", "face", "package"];

/// Full detection alarm configuration read from a camera.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DetectionConfig {
	/// PIR sensor settings (battery cameras only; `None` when unsupported).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub pir: Option<PirConfig>,
	/// Pixel motion-detection settings (`cmd 46`, `<MD>`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub motion: Option<MotionConfig>,
	/// Per-class smart / AI detection settings (`cmd 342`, `<AiDetectCfg>`).
	#[serde(default, skip_serializing_if = "Vec::is_empty")]
	pub ai: Vec<AiDetectConfig>,
}

/// Partial update to a camera's detection alarm settings.
///
/// Only fields set to `Some(...)` (and AI types present in `ai`) are modified;
/// everything else on the camera is preserved untouched via read-modify-write.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DetectionPatch {
	/// Updates to PIR settings (`cmd 212`/`213`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub pir: Option<PirPatch>,
	/// Updates to motion detection settings (`cmd 46`/`47`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub motion: Option<MotionPatch>,
	/// Updates to one or more AI detection types (`cmd 342`/`343`).
	#[serde(default, skip_serializing_if = "Vec::is_empty")]
	pub ai: Vec<AiDetectPatch>,
}

impl DetectionPatch {
	/// Whether the patch requests no changes at all.
	pub fn is_empty(&self) -> bool {
		self.pir.as_ref().is_none_or(PirPatch::is_empty)
			&& self.motion.as_ref().is_none_or(MotionPatch::is_empty)
			&& self.ai.iter().all(AiDetectPatch::is_empty)
	}

	/// Validate all value ranges before waking or contacting a camera.
	pub fn validate(&self) -> std::result::Result<(), String> {
		if let Some(pir) = &self.pir {
			pir.validate()?;
		}
		if let Some(motion) = &self.motion {
			motion.validate()?;
		}
		for ai in &self.ai {
			ai.validate()?;
		}
		Ok(())
	}
}

/// PIR sensor settings (app-scale sensitivity).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PirConfig {
	/// Whether PIR wake detection is enabled.
	pub enable: bool,
	/// PIR sensitivity on the Reolink app scale (`1..=100`, higher = more sensitive).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub sensitivity: Option<u8>,
	/// Whether "Reduce False Alarm" is enabled.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub reduce_false_alarm: Option<bool>,
	/// Minimum trigger interval in seconds (`0` = no cooldown).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub interval: Option<u32>,
	/// Firmware-reported minimum allowed interval in seconds.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub interval_min: Option<u32>,
	/// Firmware-reported maximum allowed interval in seconds.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub interval_max: Option<u32>,
}

/// Partial update to PIR sensor settings.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct PirPatch {
	/// Enable or disable PIR detection.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub enable: Option<bool>,
	/// PIR sensitivity on the app scale (`1..=100`, higher = more sensitive).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub sensitivity: Option<u8>,
	/// Enable or disable "Reduce False Alarm".
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub reduce_false_alarm: Option<bool>,
	/// Trigger interval in seconds.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub interval: Option<u32>,
}

impl PirPatch {
	/// Whether no PIR fields are set.
	pub fn is_empty(&self) -> bool {
		self.enable.is_none()
			&& self.sensitivity.is_none()
			&& self.reduce_false_alarm.is_none()
			&& self.interval.is_none()
	}

	/// Validate PIR field ranges.
	pub fn validate(&self) -> std::result::Result<(), String> {
		if let Some(s) = self.sensitivity {
			if !(1..=100).contains(&s) {
				return Err(format!("pir sensitivity {s} out of range 1..=100"));
			}
		}
		Ok(())
	}
}

/// Motion detection configuration (`cmd 46`, `<MD>`).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MotionConfig {
	/// Whether motion detection is enabled.
	pub enable: bool,
	/// Motion sensitivity on the Reolink app scale (`1..=50`, higher = more sensitive).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub sensitivity: Option<u8>,
	/// Detection zone grid (`true` bits = active detection, `false` = non-detection mask).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub zone: Option<DetectionZone>,
}

/// Partial update to motion detection configuration (`cmd 46`/`47`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct MotionPatch {
	/// Enable or disable motion detection.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub enable: Option<bool>,
	/// Motion sensitivity on the app scale (`1..=50`, higher = more sensitive).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub sensitivity: Option<u8>,
	/// Detection zone update.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub zone: Option<ZonePatch>,
}

impl MotionPatch {
	/// Whether no motion fields are set.
	pub fn is_empty(&self) -> bool {
		self.enable.is_none() && self.sensitivity.is_none() && self.zone.is_none()
	}

	/// Validate motion field ranges.
	pub fn validate(&self) -> std::result::Result<(), String> {
		if let Some(s) = self.sensitivity {
			if !(1..=50).contains(&s) {
				return Err(format!("motion sensitivity {s} out of range 1..=50"));
			}
		}
		if let Some(z) = &self.zone {
			z.validate()?;
		}
		Ok(())
	}
}

/// Normalized `[0.0, 1.0]` bounding-box size threshold for AI object filtering.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TargetSize {
	/// Fraction of frame width in `0.0..=1.0`.
	pub width: f32,
	/// Fraction of frame height in `0.0..=1.0`.
	pub height: f32,
}

impl TargetSize {
	/// Validate both dimensions are finite and within `0.0..=1.0`.
	pub fn validate(&self, label: &str) -> std::result::Result<(), String> {
		if !self.width.is_finite() || !(0.0..=1.0).contains(&self.width) {
			return Err(format!(
				"{label}.width {} out of range 0.0..=1.0",
				self.width
			));
		}
		if !self.height.is_finite() || !(0.0..=1.0).contains(&self.height) {
			return Err(format!(
				"{label}.height {} out of range 0.0..=1.0",
				self.height
			));
		}
		Ok(())
	}
}

/// Per-class smart / AI detection configuration (`cmd 342`, `<AiDetectCfg>`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AiDetectConfig {
	/// Wire AI type name (`people`, `vehicle`, `dog_cat`, `face`, `package`).
	pub ai_type: String,
	/// Detection sensitivity (`0..=100`, higher = more sensitive).
	pub sensitivity: u8,
	/// Alarm delay / stay time in seconds (`0..=8`).
	pub stay_time: u8,
	/// Minimum object bounding-box size fraction (`0.0..=1.0`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub min_size: Option<TargetSize>,
	/// Maximum object bounding-box size fraction (`0.0..=1.0`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub max_size: Option<TargetSize>,
	/// Detection zone grid (`true` = active detection, `false` = non-detection mask).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub zone: Option<DetectionZone>,
}

/// Partial update for one AI detection type (`cmd 342`/`343`).
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct AiDetectPatch {
	/// AI type name (accepts wire names and aliases such as `person`, `car`, `animal`).
	pub ai_type: String,
	/// Detection sensitivity (`0..=100`, higher = more sensitive).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub sensitivity: Option<u8>,
	/// Alarm delay / stay time in seconds (`0..=8`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub stay_time: Option<u8>,
	/// Minimum object bounding-box size fraction (`0.0..=1.0`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub min_size: Option<TargetSize>,
	/// Maximum object bounding-box size fraction (`0.0..=1.0`).
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub max_size: Option<TargetSize>,
	/// Detection zone update.
	#[serde(default, skip_serializing_if = "Option::is_none")]
	pub zone: Option<ZonePatch>,
}

impl AiDetectPatch {
	/// Whether no AI fields are set.
	pub fn is_empty(&self) -> bool {
		self.sensitivity.is_none()
			&& self.stay_time.is_none()
			&& self.min_size.is_none()
			&& self.max_size.is_none()
			&& self.zone.is_none()
	}

	/// Validate AI field ranges and type name.
	pub fn validate(&self) -> std::result::Result<(), String> {
		let ty = normalize_ai_type(&self.ai_type);
		if ty.is_empty() || !ty.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_') {
			return Err(format!("invalid ai_type {:?}", self.ai_type));
		}
		if let Some(s) = self.sensitivity {
			if s > 100 {
				return Err(format!("{ty} sensitivity {s} out of range 0..=100"));
			}
		}
		if let Some(d) = self.stay_time {
			if d > 8 {
				return Err(format!("{ty} stay_time {d} out of range 0..=8"));
			}
		}
		if let Some(min) = &self.min_size {
			min.validate("min_size")?;
		}
		if let Some(max) = &self.max_size {
			max.validate("max_size")?;
		}
		if let (Some(min), Some(max)) = (&self.min_size, &self.max_size) {
			// On Reolink firmwares, `0.0` on a maxTarget dimension means "no upper limit".
			if (max.width > 0.0 && min.width > max.width)
				|| (max.height > 0.0 && min.height > max.height)
			{
				return Err(format!(
					"{ty} min_size ({}x{}) exceeds max_size ({}x{})",
					min.width, min.height, max.width, max.height
				));
			}
		}
		if let Some(z) = &self.zone {
			z.validate()?;
		}
		Ok(())
	}
}

/// Detection / non-detection zone bitmap carried by `<MD><scope>` and
/// `<AiDetectCfg><area>`.
///
/// Bits are packed MSB-first into `value_table` (`base64`): bit 7 of byte 0 is
/// cell `(row=0, col=0)`. `true` means detection is **enabled** (included);
/// `false` means the cell is masked out (**non-detection zone**).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct DetectionZone {
	/// Effective active grid columns (`<width>`).
	pub width: u16,
	/// Effective active grid rows (`<height>`).
	pub height: u16,
	/// Wire bitmap columns (`<scope><columns>`, or `<width>` for AI).
	pub columns: u16,
	/// Wire bitmap rows (`<scope><rows>`, or `<height>` for AI).
	pub rows: u16,
	/// Base64-encoded MSB-first bitmask (`ceil(columns * rows / 8)` bytes).
	pub value_table: String,
}

impl DetectionZone {
	/// Decode the base64 bitmap into a row-major `width * height` boolean grid.
	pub fn decode_cells(&self) -> std::result::Result<Vec<bool>, String> {
		let cleaned: String = self
			.value_table
			.chars()
			.filter(|c| c.is_ascii_alphanumeric() || matches!(c, '+' | '/' | '='))
			.collect();
		let bytes = B64
			.decode(cleaned.as_bytes())
			.map_err(|e| format!("invalid zone base64: {e}"))?;
		let cols = usize::from(self.columns);
		let rows = usize::from(self.rows);
		let total_bits = cols * rows;
		if bytes.len() * 8 < total_bits {
			return Err(format!(
				"zone valueTable too short: {} bits, need {}",
				bytes.len() * 8,
				total_bits
			));
		}
		let w = usize::from(self.width).min(cols);
		let h = usize::from(self.height).min(rows);
		let mut cells = Vec::with_capacity(w * h);
		for r in 0..h {
			for c in 0..w {
				let bit_index = r * cols + c;
				let byte_idx = bit_index >> 3;
				let bit_idx = 7 - (bit_index & 7);
				cells.push(((bytes[byte_idx] >> bit_idx) & 1) != 0);
			}
		}
		Ok(cells)
	}

	/// Encode a row-major `width * height` boolean grid into a `DetectionZone`.
	pub fn encode_cells(
		width: u16,
		height: u16,
		columns: u16,
		rows: u16,
		cells: &[bool],
	) -> std::result::Result<Self, String> {
		let w = usize::from(width);
		let h = usize::from(height);
		let cols = usize::from(columns);
		let rws = usize::from(rows);
		if w > cols || h > rws {
			return Err(format!("active grid {w}x{h} exceeds bitmap {cols}x{rws}"));
		}
		if cells.len() != w * h {
			return Err(format!(
				"zone cells length {} does not match {w}x{h} ({})",
				cells.len(),
				w * h
			));
		}
		let byte_len = (cols * rws).div_ceil(8);
		let mut bytes = vec![0u8; byte_len];
		for r in 0..h {
			for c in 0..w {
				if cells[r * w + c] {
					let bit_index = r * cols + c;
					let byte_idx = bit_index >> 3;
					let bit_idx = 7 - (bit_index & 7);
					bytes[byte_idx] |= 1 << bit_idx;
				}
			}
		}
		Ok(DetectionZone {
			width,
			height,
			columns,
			rows,
			value_table: B64.encode(bytes),
		})
	}

	/// Build a full-coverage zone (all `width * height` cells enabled, zero exclusions).
	pub fn full_coverage(width: u16, height: u16, columns: u16, rows: u16) -> Self {
		let cells = vec![true; usize::from(width) * usize::from(height)];
		Self::encode_cells(width, height, columns, rows, &cells)
			.expect("full_coverage dimensions match")
	}

	/// Count `(included, total)` cells in the active `width * height` grid.
	pub fn coverage(&self) -> std::result::Result<(usize, usize), String> {
		let cells = self.decode_cells()?;
		let included = cells.iter().filter(|&&c| c).count();
		Ok((included, cells.len()))
	}

	/// Return a copy with the normalized `[0.0, 1.0]` rectangle set to `include`.
	pub fn with_rect(
		&self,
		x0: f32,
		y0: f32,
		x1: f32,
		y1: f32,
		include: bool,
	) -> std::result::Result<Self, String> {
		validate_rect(x0, y0, x1, y1)?;
		let mut cells = self.decode_cells()?;
		let w = usize::from(self.width);
		let h = usize::from(self.height);
		let c0 = ((x0 * w as f32).floor() as usize).min(w);
		let c1 = ((x1 * w as f32).ceil() as usize).min(w);
		let r0 = ((y0 * h as f32).floor() as usize).min(h);
		let r1 = ((y1 * h as f32).ceil() as usize).min(h);
		for r in r0..r1 {
			for c in c0..c1 {
				cells[r * w + c] = include;
			}
		}
		Self::encode_cells(self.width, self.height, self.columns, self.rows, &cells)
	}

	/// Render an ASCII grid (`#` = active, `.` = excluded), downsampled to at
	/// most `max_cols × max_rows` for terminal output.
	pub fn render_ascii(
		&self,
		max_cols: usize,
		max_rows: usize,
	) -> std::result::Result<String, String> {
		let cells = self.decode_cells()?;
		let w = usize::from(self.width);
		let h = usize::from(self.height);
		if w == 0 || h == 0 || max_cols == 0 || max_rows == 0 {
			return Ok(String::new());
		}
		let out_cols = w.min(max_cols);
		let out_rows = h.min(max_rows);
		let mut out = String::with_capacity((out_cols + 1) * out_rows);
		for or in 0..out_rows {
			let r0 = or * h / out_rows;
			let r1 = ((or + 1) * h / out_rows).max(r0 + 1).min(h);
			for oc in 0..out_cols {
				let c0 = oc * w / out_cols;
				let c1 = ((oc + 1) * w / out_cols).max(c0 + 1).min(w);
				let mut on = 0usize;
				let mut total = 0usize;
				for r in r0..r1 {
					for c in c0..c1 {
						if cells[r * w + c] {
							on += 1;
						}
						total += 1;
					}
				}
				let ch = if on * 2 >= total { '#' } else { '.' };
				out.push(ch);
			}
			out.push('\n');
		}
		Ok(out)
	}
}

/// How to modify a detection zone during a read-modify-write update.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum ZonePatch {
	/// Enable every cell in the active grid (remove all non-detection exclusions).
	Clear,
	/// Replace the raw base64 `valueTable` / `area` directly.
	ValueTable {
		/// Base64 MSB-first bitmap matching the camera's `columns × rows`.
		value_table: String,
	},
	/// Replace the active `width × height` boolean grid (row-major).
	Cells {
		/// Flat row-major boolean array (`true` = detect, `false` = exclude).
		cells: Vec<bool>,
	},
	/// Mask out (exclude) a normalized `[0.0, 1.0]` rectangle on top of the current zone.
	ExcludeRect {
		/// Left edge in `0.0..=1.0`.
		x0: f32,
		/// Top edge in `0.0..=1.0`.
		y0: f32,
		/// Right edge in `0.0..=1.0`.
		x1: f32,
		/// Bottom edge in `0.0..=1.0`.
		y1: f32,
	},
	/// Enable (include) a normalized `[0.0, 1.0]` rectangle on top of the current zone.
	IncludeRect {
		/// Left edge in `0.0..=1.0`.
		x0: f32,
		/// Top edge in `0.0..=1.0`.
		y0: f32,
		/// Right edge in `0.0..=1.0`.
		x1: f32,
		/// Bottom edge in `0.0..=1.0`.
		y1: f32,
	},
}

impl ZonePatch {
	/// Validate patch parameters before sending to a camera.
	pub fn validate(&self) -> std::result::Result<(), String> {
		match self {
			ZonePatch::Clear => Ok(()),
			ZonePatch::ValueTable { value_table } => {
				let cleaned: String = value_table
					.chars()
					.filter(|c| !c.is_ascii_whitespace())
					.collect();
				if cleaned.is_empty() {
					return Err("zone value_table must not be empty".into());
				}
				B64.decode(cleaned.as_bytes())
					.map(|_| ())
					.map_err(|e| format!("invalid zone value_table base64: {e}"))
			}
			ZonePatch::Cells { cells } => {
				if cells.is_empty() {
					return Err("zone cells must not be empty".into());
				}
				Ok(())
			}
			ZonePatch::ExcludeRect { x0, y0, x1, y1 }
			| ZonePatch::IncludeRect { x0, y0, x1, y1 } => validate_rect(*x0, *y0, *x1, *y1),
		}
	}

	fn apply(&self, current: &DetectionZone) -> std::result::Result<String, String> {
		match self {
			ZonePatch::Clear => Ok(DetectionZone::full_coverage(
				current.width,
				current.height,
				current.columns,
				current.rows,
			)
			.value_table),
			ZonePatch::ValueTable { value_table } => {
				let candidate = DetectionZone {
					value_table: value_table.clone(),
					..current.clone()
				};
				candidate.decode_cells()?;
				Ok(value_table.trim().to_owned())
			}
			ZonePatch::Cells { cells } => Ok(DetectionZone::encode_cells(
				current.width,
				current.height,
				current.columns,
				current.rows,
				cells,
			)?
			.value_table),
			ZonePatch::ExcludeRect { x0, y0, x1, y1 } => {
				Ok(current.with_rect(*x0, *y0, *x1, *y1, false)?.value_table)
			}
			ZonePatch::IncludeRect { x0, y0, x1, y1 } => {
				Ok(current.with_rect(*x0, *y0, *x1, *y1, true)?.value_table)
			}
		}
	}
}

fn validate_rect(x0: f32, y0: f32, x1: f32, y1: f32) -> std::result::Result<(), String> {
	for (name, v) in [("x0", x0), ("y0", y0), ("x1", x1), ("y1", y1)] {
		if !v.is_finite() || !(0.0..=1.0).contains(&v) {
			return Err(format!("zone rect {name}={v} out of range 0.0..=1.0"));
		}
	}
	if x0 >= x1 || y0 >= y1 {
		return Err(format!(
			"zone rect must satisfy x0 < x1 and y0 < y1 (got {x0},{y0}..{x1},{y1})"
		));
	}
	Ok(())
}

/// Normalize user-facing AI type names and aliases into Reolink wire names.
pub fn normalize_ai_type(raw: &str) -> String {
	match raw.trim().to_ascii_lowercase().as_str() {
		"person" | "people" | "human" => "people".to_owned(),
		"vehicle" | "car" => "vehicle".to_owned(),
		"animal" | "pet" | "dog_cat" | "dog" | "cat" => "dog_cat".to_owned(),
		"face" => "face".to_owned(),
		"package" => "package".to_owned(),
		other => other.to_owned(),
	}
}

/// Convert Reolink app PIR sensitivity (`1..=100`, higher = more sensitive)
/// into the inverted wire `<sensiValue>` (`101 - app`).
pub fn pir_app_to_wire(app: u8) -> u8 {
	101u8.saturating_sub(app.clamp(1, 100))
}

/// Convert inverted wire `<sensiValue>` into Reolink app PIR sensitivity (`1..=100`).
pub fn pir_wire_to_app(wire: u8) -> u8 {
	101u8.saturating_sub(wire).clamp(1, 100)
}

/// Convert Reolink app MD sensitivity (`1..=50`, higher = more sensitive)
/// into the inverted wire `<sensitivityDefault>` (`51 - app`).
pub fn md_app_to_wire(app: u8) -> u8 {
	51u8.saturating_sub(app.clamp(1, 50))
}

/// Convert inverted wire `<sensitivityDefault>` into Reolink app MD sensitivity (`1..=50`).
pub fn md_wire_to_app(wire: u8) -> u8 {
	51u8.saturating_sub(wire).clamp(1, 50)
}

/// Format a `[0.0, 1.0]` fraction in Reolink's exact `<AiDetectCfg>` wire
/// format: 6 decimal places and a signed 2-digit exponent (`5.000000e-01`,
/// `0.000000e+00`, `1.000000e+00`).
pub fn format_reolink_fraction(value: f32) -> String {
	let clamped = if value.is_finite() {
		f64::from(value).clamp(0.0, 1.0)
	} else {
		0.0
	};
	let raw = format!("{clamped:.6e}");
	let Some((mantissa, exp_str)) = raw.split_once('e') else {
		return raw;
	};
	let exp: i32 = exp_str.parse().unwrap_or(0);
	let sign = if exp < 0 { '-' } else { '+' };
	let mag = exp.unsigned_abs();
	let mut out = String::with_capacity(mantissa.len() + 4);
	let _ = write!(out, "{mantissa}e{sign}{mag:02}");
	out
}

/// Convert a wire [`RfAlarmCfg`] into a user-facing [`PirConfig`].
pub fn pir_config_from_rf(cfg: &RfAlarmCfg) -> PirConfig {
	let sensitivity = cfg.sensiValue.or(cfg.sensitivity).map(pir_wire_to_app);
	PirConfig {
		enable: cfg.enable != 0,
		sensitivity,
		reduce_false_alarm: cfg.reduceFalseAlarm.map(|v| v != 0),
		interval: cfg.interval,
		interval_min: cfg.intervalSecMin,
		interval_max: cfg.intervalSecMax,
	}
}

// ── Path-aware lossless XML helpers ──────────────────────────────────

/// Extract the text of the first element whose ancestor tag path matches
/// `target_path` (ignoring an optional leading `body` wrapper).
pub(crate) fn xml_text_at(xml: &str, target_path: &[&str]) -> Option<String> {
	let mut reader = Reader::from_str(xml);
	let mut stack: Vec<String> = Vec::new();
	let mut collecting = false;
	let mut text = String::new();

	loop {
		match reader.read_event() {
			Ok(XmlEvent::Start(e)) => {
				let name = e.name().0.to_owned();
				stack.push(name);
				if path_matches(&stack, target_path) {
					collecting = true;
					text.clear();
				}
			}
			Ok(XmlEvent::Empty(e)) => {
				let name = e.name().0.to_owned();
				stack.push(name);
				if path_matches(&stack, target_path) {
					return Some(String::new());
				}
				stack.pop();
			}
			Ok(XmlEvent::Text(e)) if collecting => {
				text.push_str(e.as_ref());
			}
			Ok(XmlEvent::End(_)) => {
				if collecting && path_matches(&stack, target_path) {
					return Some(text.trim().to_owned());
				}
				stack.pop();
			}
			Ok(XmlEvent::Eof) | Err(_) => return None,
			_ => {}
		}
	}
}

/// Find every byte span `(start, end)` of an element (from `<tag...>` through
/// `</tag>` or `<tag.../>`) matching `target_path`.
fn xml_element_spans(xml: &str, target_path: &[&str]) -> Vec<(usize, usize)> {
	let mut reader = Reader::from_str(xml);
	let mut stack: Vec<String> = Vec::new();
	let mut open_start: Option<usize> = None;
	let mut spans = Vec::new();

	loop {
		let before = reader.buffer_position() as usize;
		match reader.read_event() {
			Ok(XmlEvent::Start(e)) => {
				let name = e.name().0.to_owned();
				stack.push(name);
				if open_start.is_none() && path_matches(&stack, target_path) {
					open_start = Some(before);
				}
			}
			Ok(XmlEvent::Empty(e)) => {
				let after = reader.buffer_position() as usize;
				let name = e.name().0.to_owned();
				stack.push(name);
				if path_matches(&stack, target_path) {
					spans.push((before, after));
				}
				stack.pop();
			}
			Ok(XmlEvent::End(_)) => {
				let after = reader.buffer_position() as usize;
				if let Some(start) = open_start {
					if path_matches(&stack, target_path) {
						spans.push((start, after));
						open_start = None;
					}
				}
				stack.pop();
			}
			Ok(XmlEvent::Eof) | Err(_) => break,
			_ => {}
		}
	}
	spans
}

fn path_matches(stack: &[String], target: &[&str]) -> bool {
	let effective = match stack.first().map(String::as_str) {
		Some("body") => &stack[1..],
		_ => stack,
	};
	effective.len() == target.len()
		&& effective
			.iter()
			.zip(target.iter())
			.all(|(a, b)| a.as_str() == *b)
}

/// Replace all elements at `target_path` with `<tag>{value}</tag>`, preserving
/// every other byte of `xml` verbatim. Returns `true` if at least one element
/// was patched.
pub(crate) fn patch_xml_at(xml: &mut String, target_path: &[&str], value: &str) -> bool {
	let Some(&tag) = target_path.last() else {
		return false;
	};
	let spans = xml_element_spans(xml, target_path);
	if spans.is_empty() {
		return false;
	}
	let replacement = format!("<{tag}>{value}</{tag}>");
	for (start, end) in spans.into_iter().rev() {
		xml.replace_range(start..end, &replacement);
	}
	true
}

/// Parse a `cmd 46` (`GetMdAlarm`) `<MD>` XML payload into a [`MotionConfig`].
pub fn parse_md_alarm_xml(xml: &str) -> std::result::Result<MotionConfig, String> {
	let root = if xml_text_at(xml, &["MD", "channelId"]).is_some()
		|| xml_text_at(xml, &["MD", "enable"]).is_some()
		|| xml_text_at(xml, &["MD", "sensInfoNew", "sensitivityDefault"]).is_some()
	{
		"MD"
	} else if xml_text_at(xml, &["MdAlarm", "channelId"]).is_some()
		|| xml_text_at(xml, &["MdAlarm", "enable"]).is_some()
		|| xml_text_at(xml, &["MdAlarm", "sensInfoNew", "sensitivityDefault"]).is_some()
	{
		"MdAlarm"
	} else {
		return Err("MD XML missing <MD> or <MdAlarm> block".into());
	};

	let enable = xml_text_at(xml, &[root, "enable"])
		.and_then(|s| s.parse::<u8>().ok())
		.unwrap_or(1)
		!= 0;

	let raw_sens = xml_text_at(xml, &[root, "sensInfoNew", "sensitivityDefault"])
		.or_else(|| {
			xml_text_at(
				xml,
				&[
					root,
					"sensitivityInfoList",
					"sensitivityInfo",
					"sensitivity",
				],
			)
		})
		.or_else(|| xml_text_at(xml, &[root, "sensitivity"]))
		.and_then(|s| s.parse::<u8>().ok());
	let sensitivity = raw_sens.map(md_wire_to_app);

	let zone = match (
		xml_text_at(xml, &[root, "scope", "columns"]).and_then(|s| s.parse::<u16>().ok()),
		xml_text_at(xml, &[root, "scope", "rows"]).and_then(|s| s.parse::<u16>().ok()),
		xml_text_at(xml, &[root, "scope", "valueTable"]),
	) {
		(Some(columns), Some(rows), Some(value_table)) if columns > 0 && rows > 0 => {
			let width = xml_text_at(xml, &[root, "width"])
				.and_then(|s| s.parse::<u16>().ok())
				.filter(|&w| w > 0 && w <= columns)
				.unwrap_or(columns);
			let height = xml_text_at(xml, &[root, "height"])
				.and_then(|s| s.parse::<u16>().ok())
				.filter(|&h| h > 0 && h <= rows)
				.unwrap_or(rows);
			Some(DetectionZone {
				width,
				height,
				columns,
				rows,
				value_table,
			})
		}
		_ => None,
	};

	Ok(MotionConfig {
		enable,
		sensitivity,
		zone,
	})
}

/// Patch a `cmd 46` `<MD>` XML string with `patch` for `cmd 47` (`SetMdAlarm`).
pub fn patch_md_alarm_xml(xml: &str, patch: &MotionPatch) -> std::result::Result<String, String> {
	patch.validate()?;
	let current = parse_md_alarm_xml(xml)?;
	let root = if xml_text_at(xml, &["MD", "enable"]).is_some()
		|| xml_text_at(xml, &["MD", "channelId"]).is_some()
		|| xml_text_at(xml, &["MD", "sensInfoNew", "sensitivityDefault"]).is_some()
	{
		"MD"
	} else {
		"MdAlarm"
	};

	let mut out = xml.to_owned();
	if let Some(enable) = patch.enable {
		let val = if enable { "1" } else { "0" };
		if !patch_xml_at(&mut out, &[root, "enable"], val) {
			return Err(format!("MD XML missing <{root}><enable>"));
		}
	}
	if let Some(sens) = patch.sensitivity {
		let wire = md_app_to_wire(sens).to_string();
		// Real firmwares (e.g. E1 Pro) carry BOTH `<sensInfoNew><sensitivityDefault>`
		// AND the 4 schedule buckets under `<sensitivityInfoList><sensitivityInfo><sensitivity>`.
		// Patch both when present so the camera and app stay consistent.
		let patched_new = patch_xml_at(
			&mut out,
			&[root, "sensInfoNew", "sensitivityDefault"],
			&wire,
		);
		let patched_list = patch_xml_at(
			&mut out,
			&[
				root,
				"sensitivityInfoList",
				"sensitivityInfo",
				"sensitivity",
			],
			&wire,
		);
		let patched_flat = if !patched_new && !patched_list {
			patch_xml_at(&mut out, &[root, "sensitivity"], &wire)
		} else {
			false
		};
		if !patched_new && !patched_list && !patched_flat {
			return Err("MD XML missing sensitivity element".into());
		}
	}
	if let Some(zone_patch) = &patch.zone {
		let cur_zone = current
			.zone
			.as_ref()
			.ok_or_else(|| "camera MD XML has no <scope> zone".to_owned())?;
		let new_table = zone_patch.apply(cur_zone)?;
		if !patch_xml_at(&mut out, &[root, "scope", "valueTable"], &new_table) {
			return Err("MD XML missing <scope><valueTable>".into());
		}
	}
	Ok(out)
}

/// Parse supported AI detection types from a `cmd 299` (`GetAiCfg`) XML reply.
pub fn parse_ai_cfg_detect_types(xml: &str) -> Vec<String> {
	let Some(raw) = xml_text_at(xml, &["AiCfg", "detectType"]) else {
		return Vec::new();
	};
	let mut types = Vec::new();
	for token in raw.split(',') {
		let t = token.trim();
		if t.is_empty()
			|| t.eq_ignore_ascii_case("none")
			|| t.eq_ignore_ascii_case("other")
			|| t.eq_ignore_ascii_case("cry")
		{
			continue;
		}
		let owned = t.to_owned();
		if !types.contains(&owned) {
			types.push(owned);
		}
	}
	types
}

/// Parse a `cmd 342` (`GetAiAlarm`) `<AiDetectCfg>` XML payload into an [`AiDetectConfig`].
pub fn parse_ai_detect_xml(xml: &str) -> std::result::Result<AiDetectConfig, String> {
	let ai_type = xml_text_at(xml, &["AiDetectCfg", "type"])
		.filter(|s| !s.is_empty())
		.ok_or_else(|| "AiDetectCfg XML missing <type>".to_owned())?;
	let sensitivity = xml_text_at(xml, &["AiDetectCfg", "sensitivity"])
		.and_then(|s| s.parse::<u8>().ok())
		.ok_or_else(|| "AiDetectCfg XML missing <sensitivity>".to_owned())?;
	let stay_time = xml_text_at(xml, &["AiDetectCfg", "stayTime"])
		.and_then(|s| s.parse::<u8>().ok())
		.unwrap_or(0);

	let min_size = match (
		xml_text_at(xml, &["AiDetectCfg", "minTargetWidth"]).and_then(|s| s.parse::<f32>().ok()),
		xml_text_at(xml, &["AiDetectCfg", "minTargetHeight"]).and_then(|s| s.parse::<f32>().ok()),
	) {
		(Some(width), Some(height)) => Some(TargetSize { width, height }),
		_ => None,
	};
	let max_size = match (
		xml_text_at(xml, &["AiDetectCfg", "maxTargetWidth"]).and_then(|s| s.parse::<f32>().ok()),
		xml_text_at(xml, &["AiDetectCfg", "maxTargetHeight"]).and_then(|s| s.parse::<f32>().ok()),
	) {
		(Some(width), Some(height)) => Some(TargetSize { width, height }),
		_ => None,
	};

	let zone = match (
		xml_text_at(xml, &["AiDetectCfg", "width"]).and_then(|s| s.parse::<u16>().ok()),
		xml_text_at(xml, &["AiDetectCfg", "height"]).and_then(|s| s.parse::<u16>().ok()),
		xml_text_at(xml, &["AiDetectCfg", "area"]),
	) {
		(Some(width), Some(height), Some(area)) if width > 0 && height > 0 && !area.is_empty() => {
			Some(DetectionZone {
				width,
				height,
				columns: width,
				rows: height,
				value_table: area,
			})
		}
		_ => None,
	};

	Ok(AiDetectConfig {
		ai_type,
		sensitivity,
		stay_time,
		min_size,
		max_size,
		zone,
	})
}

/// Patch a `cmd 342` `<AiDetectCfg>` XML string with `patch` for `cmd 343` (`SetAiAlarm`).
pub fn patch_ai_detect_xml(
	xml: &str,
	patch: &AiDetectPatch,
) -> std::result::Result<String, String> {
	patch.validate()?;
	let current = parse_ai_detect_xml(xml)?;
	// Validate merged min/max object bounds against the camera's existing
	// configuration when the patch updates only one side, preserving Reolink's
	// zero-means-unlimited convention for max_size.
	if patch.min_size.is_some() || patch.max_size.is_some() {
		let eff_min = patch.min_size.or(current.min_size);
		let eff_max = patch.max_size.or(current.max_size);
		if let (Some(min), Some(max)) = (eff_min, eff_max) {
			if (max.width > 0.0 && min.width > max.width)
				|| (max.height > 0.0 && min.height > max.height)
			{
				return Err(format!(
					"{} min_size ({}x{}) exceeds max_size ({}x{})",
					current.ai_type, min.width, min.height, max.width, max.height
				));
			}
		}
	}
	let mut out = xml.to_owned();

	if let Some(sens) = patch.sensitivity {
		if !patch_xml_at(&mut out, &["AiDetectCfg", "sensitivity"], &sens.to_string()) {
			return Err("AiDetectCfg XML missing <sensitivity>".into());
		}
	}
	if let Some(delay) = patch.stay_time {
		if !patch_xml_at(&mut out, &["AiDetectCfg", "stayTime"], &delay.to_string()) {
			return Err("AiDetectCfg XML missing <stayTime>".into());
		}
	}
	if let Some(min) = &patch.min_size {
		let w = format_reolink_fraction(min.width);
		let h = format_reolink_fraction(min.height);
		if !patch_xml_at(&mut out, &["AiDetectCfg", "minTargetWidth"], &w)
			|| !patch_xml_at(&mut out, &["AiDetectCfg", "minTargetHeight"], &h)
		{
			return Err("AiDetectCfg XML missing minTargetWidth/minTargetHeight".into());
		}
	}
	if let Some(max) = &patch.max_size {
		let w = format_reolink_fraction(max.width);
		let h = format_reolink_fraction(max.height);
		if !patch_xml_at(&mut out, &["AiDetectCfg", "maxTargetWidth"], &w)
			|| !patch_xml_at(&mut out, &["AiDetectCfg", "maxTargetHeight"], &h)
		{
			return Err("AiDetectCfg XML missing maxTargetWidth/maxTargetHeight".into());
		}
	}
	if let Some(zone_patch) = &patch.zone {
		let cur_zone = current
			.zone
			.as_ref()
			.ok_or_else(|| "camera AiDetectCfg XML has no <area> zone".to_owned())?;
		let new_area = zone_patch.apply(cur_zone)?;
		if !patch_xml_at(&mut out, &["AiDetectCfg", "area"], &new_area) {
			return Err("AiDetectCfg XML missing <area>".into());
		}
	}
	Ok(out)
}

fn build_get_ai_alarm_xml(channel_id: u8, ai_type: &str) -> String {
	format!(
		"<?xml version=\"1.0\" encoding=\"UTF-8\" ?><body><AiDetectCfg version=\"1.1\"><chn>{channel_id}</chn><type>{ai_type}</type></AiDetectCfg></body>"
	)
}

// ── BcCamera protocol methods ────────────────────────────────────────

impl BcCamera {
	async fn raw_xml_exchange(&self, msg_id: u32, payload: Option<String>) -> Result<String> {
		let connection = self.get_connection();
		let msg_num = self.new_message_num();
		let mut sub = connection.subscribe(msg_id, msg_num).await?;
		let req = Bc {
			meta: BcMeta {
				msg_id,
				channel_id: self.channel_id,
				msg_num,
				response_code: 0,
				stream_type: 0,
				class: 0x6414,
			},
			body: BcBody::ModernMsg(ModernMsg {
				extension: Some(Extension {
					channel_id: Some(self.channel_id),
					..Default::default()
				}),
				payload: payload.map(BcPayloads::RawXml),
			}),
		};
		sub.send(req).await?;
		let msg = sub.recv().await?;
		if msg.meta.response_code != 200 {
			return Err(Error::CameraServiceUnavailable {
				id: msg.meta.msg_id,
				code: msg.meta.response_code,
			});
		}
		match msg.body {
			BcBody::ModernMsg(ModernMsg {
				payload: Some(BcPayloads::RawXml(xml)),
				..
			}) => Ok(xml),
			_ => Err(Error::UnintelligibleReply {
				reply: std::sync::Arc::new(msg),
				why: "Expected raw XML reply",
			}),
		}
	}

	async fn raw_xml_set(&self, msg_id: u32, payload: String) -> Result<()> {
		let connection = self.get_connection();
		let msg_num = self.new_message_num();
		let mut sub = connection.subscribe(msg_id, msg_num).await?;
		let req = Bc {
			meta: BcMeta {
				msg_id,
				channel_id: self.channel_id,
				msg_num,
				response_code: 0,
				stream_type: 0,
				class: 0x6414,
			},
			body: BcBody::ModernMsg(ModernMsg {
				extension: Some(Extension {
					channel_id: Some(self.channel_id),
					..Default::default()
				}),
				payload: Some(BcPayloads::RawXml(payload)),
			}),
		};
		sub.send(req).await?;
		super::set_helpers::await_set_reply_with_quirk(
			&mut sub,
			super::set_helpers::SET_QUIRK_TIMEOUT,
		)
		.await
	}

	/// Fetch the raw `<MD>` XML from `cmd 46` (`GetMdAlarm`).
	pub async fn get_md_alarm_raw(&self) -> Result<String> {
		self.raw_xml_exchange(MSG_ID_GET_MD_ALARM, None).await
	}

	/// Read motion detection settings (`cmd 46`).
	pub async fn get_md_alarm(&self) -> Result<MotionConfig> {
		let xml = self.get_md_alarm_raw().await?;
		parse_md_alarm_xml(&xml).map_err(|_| Error::Other("Failed to parse MD alarm XML"))
	}

	/// Read-modify-write motion detection settings (`cmd 46` → `cmd 47`) and
	/// return the read-back [`MotionConfig`].
	pub async fn set_md_alarm(&self, patch: &MotionPatch) -> Result<MotionConfig> {
		patch
			.validate()
			.map_err(|_| Error::Other("Invalid motion detection patch"))?;
		if patch.is_empty() {
			return self.get_md_alarm().await;
		}
		let current = self.get_md_alarm_raw().await?;
		let patched = patch_md_alarm_xml(&current, patch)
			.map_err(|_| Error::Other("Failed to patch MD alarm XML"))?;
		self.raw_xml_set(MSG_ID_SET_MD_ALARM, patched).await?;
		self.get_md_alarm().await
	}

	/// Fetch the raw `<AiCfg>` XML from `cmd 299` (`GetAiCfg`).
	pub async fn get_ai_cfg_raw(&self) -> Result<String> {
		self.raw_xml_exchange(MSG_ID_GET_AI_CFG, None).await
	}

	/// List the AI detection types advertised by `cmd 299` (`<detectType>`).
	pub async fn get_ai_detect_types(&self) -> Result<Vec<String>> {
		let xml = self.get_ai_cfg_raw().await?;
		Ok(parse_ai_cfg_detect_types(&xml))
	}

	/// Fetch the raw `<AiDetectCfg>` XML from `cmd 342` (`GetAiAlarm`) for `ai_type`.
	pub async fn get_ai_alarm_raw(&self, ai_type: &str) -> Result<String> {
		let norm = normalize_ai_type(ai_type);
		let body = build_get_ai_alarm_xml(self.channel_id, &norm);
		self.raw_xml_exchange(MSG_ID_GET_AI_ALARM, Some(body)).await
	}

	/// Read per-class AI detection settings (`cmd 342`).
	pub async fn get_ai_alarm(&self, ai_type: &str) -> Result<AiDetectConfig> {
		let xml = self.get_ai_alarm_raw(ai_type).await?;
		parse_ai_detect_xml(&xml).map_err(|_| Error::Other("Failed to parse AiDetectCfg XML"))
	}

	/// Read-modify-write per-class AI detection settings (`cmd 342` → `cmd 343`)
	/// and return the read-back [`AiDetectConfig`].
	pub async fn set_ai_alarm(&self, patch: &AiDetectPatch) -> Result<AiDetectConfig> {
		patch
			.validate()
			.map_err(|_| Error::Other("Invalid AI detection patch"))?;
		let norm = normalize_ai_type(&patch.ai_type);
		if patch.is_empty() {
			return self.get_ai_alarm(&norm).await;
		}
		let current = self.get_ai_alarm_raw(&norm).await?;
		let patched = patch_ai_detect_xml(&current, patch)
			.map_err(|_| Error::Other("Failed to patch AiDetectCfg XML"))?;
		self.raw_xml_set(MSG_ID_SET_AI_ALARM, patched).await?;
		self.get_ai_alarm(&norm).await
	}

	/// Read-modify-write PIR settings (`cmd 212` → `cmd 213`) and return the
	/// read-back [`PirConfig`].
	pub async fn set_pir_config(&self, patch: &PirPatch) -> Result<PirConfig> {
		patch
			.validate()
			.map_err(|_| Error::Other("Invalid PIR detection patch"))?;
		let mut cfg = self.get_pirstate().await?;
		if patch.is_empty() {
			return Ok(pir_config_from_rf(&cfg));
		}
		if let Some(enable) = patch.enable {
			cfg.enable = u8::from(enable);
		}
		if let Some(sens) = patch.sensitivity {
			let wire = pir_app_to_wire(sens);
			if cfg.sensiValue.is_some() || cfg.sensitivity.is_none() {
				cfg.sensiValue = Some(wire);
			} else {
				cfg.sensitivity = Some(wire);
			}
		}
		if let Some(reduce) = patch.reduce_false_alarm {
			cfg.reduceFalseAlarm = Some(u8::from(reduce));
		}
		if let Some(interval) = patch.interval {
			cfg.interval = Some(interval);
		}
		self.set_pirstate(cfg).await?;
		let readback = self.get_pirstate().await?;
		Ok(pir_config_from_rf(&readback))
	}

	/// Read all supported detection settings (PIR, motion detection, and every
	/// supported AI detection type) in one session.
	pub async fn get_detection_config(&self) -> Result<DetectionConfig> {
		let mut first_err: Option<Error> = None;

		let pir = match self.get_pirstate().await {
			Ok(rf) => Some(pir_config_from_rf(&rf)),
			Err(Error::MissingAbility { .. } | Error::CameraServiceUnavailable { .. }) => None,
			Err(e) => {
				first_err.get_or_insert(e);
				None
			}
		};

		let motion = match self.get_md_alarm().await {
			Ok(md) => Some(md),
			Err(Error::CameraServiceUnavailable { .. }) => None,
			Err(e) => {
				first_err.get_or_insert(e);
				None
			}
		};

		let ai_types = match self.get_ai_detect_types().await {
			Ok(types) if !types.is_empty() => types,
			Ok(_) | Err(Error::CameraServiceUnavailable { .. }) => {
				CANONICAL_AI_TYPES.iter().map(|s| (*s).to_owned()).collect()
			}
			Err(e) => {
				first_err.get_or_insert(e);
				Vec::new()
			}
		};

		let mut ai = Vec::new();
		for ty in ai_types {
			match self.get_ai_alarm(&ty).await {
				Ok(cfg) => ai.push(cfg),
				Err(Error::CameraServiceUnavailable { .. } | Error::UnintelligibleReply { .. }) => {
				}
				Err(e) => {
					first_err.get_or_insert(e);
				}
			}
		}

		if pir.is_none() && motion.is_none() && ai.is_empty() {
			if let Some(err) = first_err {
				return Err(err);
			}
		}

		Ok(DetectionConfig { pir, motion, ai })
	}

	/// Apply a [`DetectionPatch`] (PIR, motion, and/or AI settings) and return
	/// the verified post-write [`DetectionConfig`].
	pub async fn set_detection_config(&self, patch: &DetectionPatch) -> Result<DetectionConfig> {
		patch
			.validate()
			.map_err(|_| Error::Other("Invalid detection patch"))?;
		if let Some(pir) = &patch.pir {
			if !pir.is_empty() {
				self.set_pir_config(pir).await?;
			}
		}
		if let Some(motion) = &patch.motion {
			if !motion.is_empty() {
				self.set_md_alarm(motion).await?;
			}
		}
		for ai in &patch.ai {
			if !ai.is_empty() {
				self.set_ai_alarm(ai).await?;
			}
		}
		self.get_detection_config().await
	}
}

#[cfg(test)]
mod tests {
	use super::*;

	const SAMPLE_MD_XML: &str = r#"<?xml version="1.0" encoding="UTF-8" ?>
<body>
<MD version="1.1">
<channelId>0</channelId>
<enable>1</enable>
<usepir>0</usepir>
<width>4</width>
<height>2</height>
<scope>
<columns>8</columns>
<rows>2</rows>
<valueTable>8PA=</valueTable>
</scope>
<sensInfoNew>
<sensitivityDefault>20</sensitivityDefault>
<sensInfoList />
</sensInfoNew>
<sensitivityInfoList>
<sensitivityInfo>
<id>0</id>
<enable>1</enable>
<sensitivity>15</sensitivity>
</sensitivityInfo>
</sensitivityInfoList>
<extraCameraTag>keep-me</extraCameraTag>
</MD>
</body>"#;

	const SAMPLE_AI_CFG_XML: &str = r#"<?xml version="1.0" encoding="UTF-8" ?>
<body>
<AiCfg version="1.1">
<chn>0</chn>
<detectType>people,vehicle,dog_cat,cry</detectType>
</AiCfg>
</body>"#;

	const SAMPLE_AI_PEOPLE_XML: &str = r#"<?xml version="1.0" encoding="UTF-8" ?>
<body>
<AiDetectCfg version="1.1">
<chn>0</chn>
<type>people</type>
<sensitivity>75</sensitivity>
<stayTime>2</stayTime>
<minTargetHeight>5.000000e-02</minTargetHeight>
<minTargetWidth>3.000000e-02</minTargetWidth>
<maxTargetHeight>8.000000e-01</maxTargetHeight>
<maxTargetWidth>6.000000e-01</maxTargetWidth>
<width>4</width>
<height>2</height>
<area>/w==</area>
<keepField>preserved</keepField>
</AiDetectCfg>
</body>"#;

	#[test]
	fn sensitivity_conversions_roundtrip() {
		assert_eq!(pir_app_to_wire(100), 1);
		assert_eq!(pir_app_to_wire(90), 11);
		assert_eq!(pir_app_to_wire(1), 100);
		assert_eq!(pir_wire_to_app(11), 90);
		assert_eq!(pir_wire_to_app(1), 100);
		assert_eq!(pir_wire_to_app(100), 1);

		assert_eq!(md_app_to_wire(50), 1);
		assert_eq!(md_app_to_wire(31), 20);
		assert_eq!(md_app_to_wire(1), 50);
		assert_eq!(md_wire_to_app(20), 31);
		assert_eq!(md_wire_to_app(1), 50);
		assert_eq!(md_wire_to_app(50), 1);
	}

	#[test]
	fn reolink_fraction_format_uses_two_digit_exponent() {
		assert_eq!(format_reolink_fraction(0.0), "0.000000e+00");
		assert_eq!(format_reolink_fraction(1.0), "1.000000e+00");
		assert_eq!(format_reolink_fraction(0.5), "5.000000e-01");
		assert_eq!(format_reolink_fraction(0.05), "5.000000e-02");
		assert_eq!(format_reolink_fraction(-0.5), "0.000000e+00");
		assert_eq!(format_reolink_fraction(2.5), "1.000000e+00");
		assert_eq!(format_reolink_fraction(f32::NAN), "0.000000e+00");
	}

	#[test]
	fn normalize_ai_type_aliases() {
		assert_eq!(normalize_ai_type("person"), "people");
		assert_eq!(normalize_ai_type("People"), "people");
		assert_eq!(normalize_ai_type("car"), "vehicle");
		assert_eq!(normalize_ai_type("animal"), "dog_cat");
		assert_eq!(normalize_ai_type("pet"), "dog_cat");
		assert_eq!(normalize_ai_type("package"), "package");
		assert_eq!(normalize_ai_type("face"), "face");
	}

	#[test]
	fn detection_zone_bitmap_roundtrip_and_rect() {
		// 4x2 active inside 8x2 bitmap: row 0 = [1,1,1,1,0,0,0,0] = 0xF0, row 1 = 0xF0
		// Base64([0xF0, 0xF0]) = "8PA="
		let zone = DetectionZone::full_coverage(4, 2, 8, 2);
		assert_eq!(zone.value_table, "8PA=");
		assert_eq!(zone.coverage().unwrap(), (8, 8));

		// Exclude top half (row 0): row 0 = 0x00, row 1 = 0xF0
		let masked = zone.with_rect(0.0, 0.0, 1.0, 0.5, false).unwrap();
		assert_eq!(masked.coverage().unwrap(), (4, 8));
		let cells = masked.decode_cells().unwrap();
		assert_eq!(
			cells,
			vec![false, false, false, false, true, true, true, true]
		);
		assert_eq!(masked.render_ascii(4, 2).unwrap(), "....\n####\n");

		// Re-include top-left quarter
		let restored = masked.with_rect(0.0, 0.0, 0.5, 0.5, true).unwrap();
		assert_eq!(restored.coverage().unwrap(), (6, 8));
	}

	#[test]
	fn parse_and_patch_md_alarm_preserves_siblings() {
		let cfg = parse_md_alarm_xml(SAMPLE_MD_XML).unwrap();
		assert!(cfg.enable);
		assert_eq!(cfg.sensitivity, Some(31)); // 51 - 20
		let zone = cfg.zone.as_ref().unwrap();
		assert_eq!(
			(zone.width, zone.height, zone.columns, zone.rows),
			(4, 2, 8, 2)
		);
		assert_eq!(zone.coverage().unwrap(), (8, 8));

		let patch = MotionPatch {
			enable: Some(false),
			sensitivity: Some(45),
			zone: Some(ZonePatch::ExcludeRect {
				x0: 0.0,
				y0: 0.0,
				x1: 1.0,
				y1: 0.5,
			}),
		};
		let patched = patch_md_alarm_xml(SAMPLE_MD_XML, &patch).unwrap();
		// Nested sensitivityInfo/enable must stay untouched while MD/enable became 0
		assert!(patched.contains("<extraCameraTag>keep-me</extraCameraTag>"));
		assert_eq!(
			xml_text_at(&patched, &["MD", "enable"]).as_deref(),
			Some("0")
		);
		assert_eq!(
			xml_text_at(
				&patched,
				&["MD", "sensitivityInfoList", "sensitivityInfo", "enable"]
			)
			.as_deref(),
			Some("1")
		);
		assert_eq!(
			xml_text_at(&patched, &["MD", "sensInfoNew", "sensitivityDefault"]).as_deref(),
			Some("6") // 51 - 45
		);
		let reparsed = parse_md_alarm_xml(&patched).unwrap();
		assert!(!reparsed.enable);
		assert_eq!(reparsed.sensitivity, Some(45));
		assert_eq!(reparsed.zone.unwrap().coverage().unwrap(), (4, 8));
	}

	#[test]
	fn parse_and_patch_ai_detect_preserves_siblings() {
		assert_eq!(
			parse_ai_cfg_detect_types(SAMPLE_AI_CFG_XML),
			vec!["people", "vehicle", "dog_cat"]
		);
		let cfg = parse_ai_detect_xml(SAMPLE_AI_PEOPLE_XML).unwrap();
		assert_eq!(cfg.ai_type, "people");
		assert_eq!(cfg.sensitivity, 75);
		assert_eq!(cfg.stay_time, 2);
		assert!((cfg.min_size.unwrap().width - 0.03).abs() < 1e-6);
		assert!((cfg.max_size.unwrap().height - 0.80).abs() < 1e-6);
		assert_eq!(cfg.zone.as_ref().unwrap().coverage().unwrap(), (8, 8));

		let patch = AiDetectPatch {
			ai_type: "person".into(),
			sensitivity: Some(95),
			stay_time: Some(0),
			min_size: Some(TargetSize {
				width: 0.0,
				height: 0.0,
			}),
			max_size: Some(TargetSize {
				width: 1.0,
				height: 1.0,
			}),
			zone: Some(ZonePatch::Clear),
		};
		let patched = patch_ai_detect_xml(SAMPLE_AI_PEOPLE_XML, &patch).unwrap();
		assert!(patched.contains("<keepField>preserved</keepField>"));
		assert!(patched.contains("<minTargetWidth>0.000000e+00</minTargetWidth>"));
		assert!(patched.contains("<maxTargetHeight>1.000000e+00</maxTargetHeight>"));
		let reparsed = parse_ai_detect_xml(&patched).unwrap();
		assert_eq!(reparsed.sensitivity, 95);
		assert_eq!(reparsed.stay_time, 0);
		assert_eq!(reparsed.min_size.unwrap().width, 0.0);
		assert_eq!(reparsed.max_size.unwrap().height, 1.0);
	}

	#[test]
	fn patch_validation_rejects_bad_ranges() {
		assert!(PirPatch {
			sensitivity: Some(0),
			..Default::default()
		}
		.validate()
		.is_err());
		assert!(PirPatch {
			sensitivity: Some(101),
			..Default::default()
		}
		.validate()
		.is_err());
		assert!(MotionPatch {
			sensitivity: Some(51),
			..Default::default()
		}
		.validate()
		.is_err());
		assert!(AiDetectPatch {
			ai_type: "people".into(),
			sensitivity: Some(101),
			..Default::default()
		}
		.validate()
		.is_err());
		assert!(AiDetectPatch {
			ai_type: "people".into(),
			stay_time: Some(9),
			..Default::default()
		}
		.validate()
		.is_err());
		assert!(AiDetectPatch {
			ai_type: "people".into(),
			min_size: Some(TargetSize {
				width: 0.6,
				height: 0.2
			}),
			max_size: Some(TargetSize {
				width: 0.5,
				height: 0.8
			}),
			..Default::default()
		}
		.validate()
		.is_err());
		assert!(ZonePatch::ExcludeRect {
			x0: 0.5,
			y0: 0.0,
			x1: 0.5,
			y1: 1.0
		}
		.validate()
		.is_err());
	}

	#[tokio::test]
	async fn get_and_set_detection_config_mock_roundtrip() {
		let pir_before = RfAlarmCfg {
			version: "1.1".into(),
			enable: 1,
			sensiValue: Some(51), // app 50
			reduceFalseAlarm: Some(1),
			interval: Some(10),
			intervalSecMin: Some(5),
			intervalSecMax: Some(120),
			..Default::default()
		};
		let pir_after = RfAlarmCfg {
			sensiValue: Some(11), // app 90
			reduceFalseAlarm: Some(0),
			..pir_before.clone()
		};

		let md_after = patch_md_alarm_xml(
			SAMPLE_MD_XML,
			&MotionPatch {
				sensitivity: Some(45),
				..Default::default()
			},
		)
		.unwrap();
		let ai_after = patch_ai_detect_xml(
			SAMPLE_AI_PEOPLE_XML,
			&AiDetectPatch {
				ai_type: "people".into(),
				sensitivity: Some(90),
				stay_time: Some(0),
				..Default::default()
			},
		)
		.unwrap();

		let mock = MockConnection::new()
			// set_pir_config: GET 212 -> SET 213 -> GET 212
			.expect_msg(MSG_ID_GET_PIR_ALARM)
			.reply_with({
				let p = pir_before.clone();
				move |req| {
					reply_200_xml(
						req,
						BcXml {
							rf_alarm_cfg: Some(p),
							..Default::default()
						},
					)
				}
			})
			.expect_msg(MSG_ID_START_PIR_ALARM)
			.reply_with_xml(|req, xml| {
				let cfg = xml.rf_alarm_cfg.as_ref().unwrap();
				assert_eq!(cfg.sensiValue, Some(11));
				assert_eq!(cfg.reduceFalseAlarm, Some(0));
				reply_200_empty(req)
			})
			.expect_msg(MSG_ID_GET_PIR_ALARM)
			.reply_with({
				let p = pir_after.clone();
				move |req| {
					reply_200_xml(
						req,
						BcXml {
							rf_alarm_cfg: Some(p),
							..Default::default()
						},
					)
				}
			})
			// set_md_alarm: GET 46 -> SET 47 -> GET 46
			.expect_msg(MSG_ID_GET_MD_ALARM)
			.reply_with(|req| reply_200_raw_xml(req, SAMPLE_MD_XML))
			.expect_msg(MSG_ID_SET_MD_ALARM)
			.reply_with(|req| {
				let BcBody::ModernMsg(ModernMsg {
					payload: Some(BcPayloads::RawXml(xml)),
					..
				}) = &req.body
				else {
					panic!("expected raw XML on SetMdAlarm");
				};
				assert_eq!(
					xml_text_at(xml, &["MD", "sensInfoNew", "sensitivityDefault"]).as_deref(),
					Some("6")
				);
				reply_200_empty(req)
			})
			.expect_msg(MSG_ID_GET_MD_ALARM)
			.reply_with({
				let m = md_after.clone();
				move |req| reply_200_raw_xml(req, m)
			})
			// set_ai_alarm: GET 342 -> SET 343 -> GET 342
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_200_raw_xml(req, SAMPLE_AI_PEOPLE_XML))
			.expect_msg(MSG_ID_SET_AI_ALARM)
			.reply_with(|req| {
				let BcBody::ModernMsg(ModernMsg {
					payload: Some(BcPayloads::RawXml(xml)),
					..
				}) = &req.body
				else {
					panic!("expected raw XML on SetAiAlarm");
				};
				assert_eq!(
					xml_text_at(xml, &["AiDetectCfg", "sensitivity"]).as_deref(),
					Some("90")
				);
				assert_eq!(
					xml_text_at(xml, &["AiDetectCfg", "stayTime"]).as_deref(),
					Some("0")
				);
				reply_200_empty(req)
			})
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with({
				let a = ai_after.clone();
				move |req| reply_200_raw_xml(req, a)
			})
			// final get_detection_config readback: 212, 46, 299, 342(people), 342(vehicle -> 400), 342(dog_cat -> 400)
			.expect_msg(MSG_ID_GET_PIR_ALARM)
			.reply_with({
				let p = pir_after.clone();
				move |req| {
					reply_200_xml(
						req,
						BcXml {
							rf_alarm_cfg: Some(p),
							..Default::default()
						},
					)
				}
			})
			.expect_msg(MSG_ID_GET_MD_ALARM)
			.reply_with({
				let m = md_after.clone();
				move |req| reply_200_raw_xml(req, m)
			})
			.expect_msg(MSG_ID_GET_AI_CFG)
			.reply_with(|req| reply_200_raw_xml(req, SAMPLE_AI_CFG_XML))
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with({
				let a = ai_after.clone();
				move |req| reply_200_raw_xml(req, a)
			})
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_err_code(req, 400))
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_err_code(req, 400))
			.build()
			.await;

		let cam = BcCamera::from_mock_connection(mock).await;
		cam.test_set_ability("rfAlarm", true).await;

		let patch = DetectionPatch {
			pir: Some(PirPatch {
				sensitivity: Some(90),
				reduce_false_alarm: Some(false),
				..Default::default()
			}),
			motion: Some(MotionPatch {
				sensitivity: Some(45),
				..Default::default()
			}),
			ai: vec![AiDetectPatch {
				ai_type: "person".into(),
				sensitivity: Some(90),
				stay_time: Some(0),
				..Default::default()
			}],
		};
		let result = cam.set_detection_config(&patch).await.expect("ok");
		assert_eq!(result.pir.as_ref().unwrap().sensitivity, Some(90));
		assert_eq!(result.pir.as_ref().unwrap().reduce_false_alarm, Some(false));
		assert_eq!(result.motion.as_ref().unwrap().sensitivity, Some(45));
		assert_eq!(result.ai.len(), 1);
		assert_eq!(result.ai[0].ai_type, "people");
		assert_eq!(result.ai[0].sensitivity, 90);
		assert_eq!(result.ai[0].stay_time, 0);
	}

	#[tokio::test]
	async fn get_detection_config_wired_camera_without_pir_succeeds() {
		let mock = MockConnection::new()
			// No rfAlarm ability -> get_pirstate returns MissingAbility without sending 212
			.expect_msg(MSG_ID_GET_MD_ALARM)
			.reply_with(|req| reply_200_raw_xml(req, SAMPLE_MD_XML))
			.expect_msg(MSG_ID_GET_AI_CFG)
			.reply_with(|req| reply_err_code(req, 400))
			// Fallback probes CANONICAL_AI_TYPES (5 calls)
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_200_raw_xml(req, SAMPLE_AI_PEOPLE_XML))
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_err_code(req, 400))
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_err_code(req, 400))
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_err_code(req, 400))
			.expect_msg(MSG_ID_GET_AI_ALARM)
			.reply_with(|req| reply_err_code(req, 400))
			.build()
			.await;

		let cam = BcCamera::from_mock_connection(mock).await;
		let cfg = cam.get_detection_config().await.expect("ok");
		assert!(cfg.pir.is_none());
		assert_eq!(cfg.motion.as_ref().unwrap().sensitivity, Some(31));
		assert_eq!(cfg.ai.len(), 1);
		assert_eq!(cfg.ai[0].ai_type, "people");
	}

	#[test]
	fn e1_pro_real_shape_md_patches_both_sens_blocks_and_preserves_siblings() {
		let full_md = DetectionZone::full_coverage(90, 50, 96, 64);
		assert_eq!(full_md.coverage().unwrap(), (4500, 4500));
		let xml = format!(
			r#"<?xml version="1.0" encoding="UTF-8" ?>
<body>
<MD version="1.1">
<channelId>0</channelId>
<enable>1</enable>
<usepir>0</usepir>
<width>90</width>
<height>50</height>
<scope>
<columns>96</columns>
<rows>64</rows>
<valueTable>{}</valueTable>
</scope>
<sensitivityInfoList>
<sensitivityInfo><id>0</id><sensitivity>10</sensitivity></sensitivityInfo>
<sensitivityInfo><id>1</id><sensitivity>10</sensitivity></sensitivityInfo>
</sensitivityInfoList>
<sensInfoNew>
<sensitivityDefault>10</sensitivityDefault>
<sensInfoList />
</sensInfoNew>
<handleException><handleType>none</handleType></handleException>
</MD>
</body>"#,
			full_md.value_table
		);
		let parsed = parse_md_alarm_xml(&xml).unwrap();
		assert_eq!(parsed.sensitivity, Some(41)); // 51 - 10
		let patched = patch_md_alarm_xml(
			&xml,
			&MotionPatch {
				sensitivity: Some(46),
				..Default::default()
			},
		)
		.unwrap();
		assert_eq!(
			xml_text_at(&patched, &["MD", "sensInfoNew", "sensitivityDefault"]).as_deref(),
			Some("5")
		);
		// Every schedule bucket under sensitivityInfoList must also be updated to 5.
		assert!(!patched.contains("<sensitivity>10</sensitivity>"));
		assert!(patched.contains("<sensitivity>5</sensitivity>"));
		assert!(
			patched.contains("<handleException><handleType>none</handleType></handleException>")
		);
	}

	#[test]
	fn ai_patch_allows_zero_max_size_unlimited_convention() {
		// Reolink firmwares store 0.0 for maxTargetWidth/Height when no upper limit is set.
		let patch = AiDetectPatch {
			ai_type: "people".into(),
			min_size: Some(TargetSize {
				width: 0.05,
				height: 0.08,
			}),
			max_size: Some(TargetSize {
				width: 0.0,
				height: 0.0,
			}),
			..Default::default()
		};
		assert!(patch.validate().is_ok());

		// Non-zero max smaller than min must still be rejected.
		let bad = AiDetectPatch {
			ai_type: "people".into(),
			min_size: Some(TargetSize {
				width: 0.3,
				height: 0.1,
			}),
			max_size: Some(TargetSize {
				width: 0.2,
				height: 0.5,
			}),
			..Default::default()
		};
		assert!(bad.validate().is_err());
	}

	#[test]
	fn patch_ai_detect_xml_validates_merged_bounds_against_current() {
		// Current XML has min 0.05x0.10 and max 0.60x0.80.
		let xml = r#"<?xml version="1.0" encoding="UTF-8" ?><body><AiDetectCfg version="1.1">
<chn>0</chn><type>people</type><sensitivity>75</sensitivity><stayTime>0</stayTime>
<minTargetWidth>5.000000e-02</minTargetWidth><minTargetHeight>1.000000e-01</minTargetHeight>
<maxTargetWidth>6.000000e-01</maxTargetWidth><maxTargetHeight>8.000000e-01</maxTargetHeight>
</AiDetectCfg></body>"#;

		// Setting only min_size wider than current max_size (0.60) must fail.
		let err = patch_ai_detect_xml(
			xml,
			&AiDetectPatch {
				ai_type: "people".into(),
				min_size: Some(TargetSize {
					width: 0.70,
					height: 0.10,
				}),
				..Default::default()
			},
		)
		.unwrap_err();
		assert!(err.contains("exceeds max_size"), "{err}");

		// Setting only max_size narrower than current min_size (0.05) must fail.
		let err = patch_ai_detect_xml(
			xml,
			&AiDetectPatch {
				ai_type: "people".into(),
				max_size: Some(TargetSize {
					width: 0.02,
					height: 0.80,
				}),
				..Default::default()
			},
		)
		.unwrap_err();
		assert!(err.contains("exceeds max_size"), "{err}");

		// Setting only max_size to 0.0x0.0 (unlimited) must succeed.
		assert!(patch_ai_detect_xml(
			xml,
			&AiDetectPatch {
				ai_type: "people".into(),
				max_size: Some(TargetSize {
					width: 0.0,
					height: 0.0,
				}),
				..Default::default()
			},
		)
		.is_ok());
	}
}
