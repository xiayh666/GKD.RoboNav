//! Thin helpers over rclrs parameter declaration (read-only, with defaults).
use rclrs::Node;
use std::{error::Error, sync::Arc};

pub type Result<T> = std::result::Result<T, Box<dyn Error>>;

pub fn number(node: &Node, name: &str, default: f64) -> Result<f64> {
    Ok(node.declare_parameter(name).default(default).read_only()?.get())
}
pub fn integer(node: &Node, name: &str, default: i64) -> Result<i64> {
    Ok(node.declare_parameter(name).default(default).read_only()?.get())
}
pub fn flag(node: &Node, name: &str, default: bool) -> Result<bool> {
    Ok(node.declare_parameter(name).default(default).read_only()?.get())
}
pub fn text(node: &Node, name: &str, default: &str) -> Result<String> {
    let value: Arc<str> = node
        .declare_parameter(name)
        .default(Arc::from(default))
        .read_only()?
        .get();
    Ok(value.to_string())
}
pub fn numbers(node: &Node, name: &str, default: &[f64]) -> Result<Vec<f64>> {
    let value: Arc<[f64]> = node
        .declare_parameter(name)
        .default(Arc::from(default))
        .read_only()?
        .get();
    Ok(value.to_vec())
}
