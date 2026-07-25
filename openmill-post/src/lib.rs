pub mod centroid;
pub mod fanuc;
pub mod feed_rate;
pub mod grbl;
pub mod linuxcnc;
pub mod mach3;
pub mod mach4;
pub mod traits;

pub use centroid::CentroidPost;
pub use fanuc::FanucPost;
pub use feed_rate::{
    compute_inverse_time_feed, inverse_time_feed_from_joints, MAX_ROTARY_VELOCITY,
};
pub use grbl::GrblPost;
pub use linuxcnc::LinuxCncPost;
pub use mach3::Mach3Post;
pub use mach4::Mach4Post;
pub use traits::PostProcessor;

pub use openmill_core::{PostConfig, Units};

pub const POST_PROCESSOR_NAMES: &[&str] = &[
    "LinuxCNC",
    "GRBL",
    "Fanuc",
    "Mach3",
    "Mach4",
    "Centroid",
];

pub fn get_post(name: &str) -> Box<dyn PostProcessor> {
    match name {
        "GRBL"     => Box::new(GrblPost),
        "Fanuc"    => Box::new(FanucPost),
        "Mach3"    => Box::new(Mach3Post),
        "Mach4"    => Box::new(Mach4Post),
        "Centroid" => Box::new(CentroidPost),
        _          => Box::new(LinuxCncPost),
    }
}
