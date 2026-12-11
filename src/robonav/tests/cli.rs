use std::{
    io::Write,
    process::{Command, Stdio},
};
// 非法JSON不进入算法；下一条有效包仍可从新会话初始化。
#[test]
fn malformed_line_is_reported_and_next_packet_recovers() {
    let mut child = Command::new(env!("CARGO_BIN_EXE_robonav"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .unwrap();
    let input = serde_json::json!({"schema_version":1,"generation":vec![0;16],"sequence":1,"begin_ns":0,"end_ns":100000000,"points":[],"imu":[{"time_ns":100000000,"gyro_rad_s":[0,0,0],"acceleration_g":[0,0,1]}]});
    let mut stdin = child.stdin.take().unwrap();
    writeln!(stdin, "not json").unwrap();
    writeln!(stdin, "{input}").unwrap();
    drop(stdin);
    let result = child.wait_with_output().unwrap();
    assert!(result.status.success());
    let rows: Vec<serde_json::Value> = String::from_utf8(result.stdout)
        .unwrap()
        .lines()
        .map(|s| serde_json::from_str(s).unwrap())
        .collect();
    assert_eq!(rows[0]["state"], "invalid_input");
    assert!(rows[0]["grid"].is_null());
    assert_eq!(rows[1]["state"], "initializing");
    assert_eq!(rows[1]["resets"], 1);
}
// 输入行上限在JSON解析前检查，拒绝超大包并失败退出。
#[test]
fn oversized_line_fails_without_unbounded_json_parse() {
    let mut child = Command::new(env!("CARGO_BIN_EXE_robonav"))
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .unwrap();
    let mut stdin = child.stdin.take().unwrap();
    let _ = stdin.write_all(&vec![b' '; 4 * 1024 * 1024 + 1]);
    drop(stdin);
    let result = child.wait_with_output().unwrap();
    assert!(!result.status.success());
    assert!(String::from_utf8(result.stderr).unwrap().contains("4MB"));
    assert!(result.stdout.is_empty());
}
