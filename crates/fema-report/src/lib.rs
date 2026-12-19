//! HTML and PDF analysis reports.

pub mod error;

pub mod html;

pub mod model;

pub mod pdf;

pub mod raster;

pub use error::ReportError;
pub use html::write_html;
pub use model::{
    KeyResult, KeyValueRow, MaterialRow, ReportData, ReportTable, Verdict, build_report_data,
    build_report_data_with_config,
};
pub use pdf::write_pdf;
pub use raster::{
    ImageOptions, ReportImage, VIEW_ALL, VIEW_ISO, VIEW_X_FRONT, VIEW_Z_TOP, render_images,
};
