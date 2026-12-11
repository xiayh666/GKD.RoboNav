//! Bounded JSON-lines runtime: one sensor packet in, one native result out.
use robonav::{Config, Packet, Pipeline};
use std::{
    error::Error,
    fs,
    io::{self, BufRead, BufReader, Read, Write},
};
fn run() -> Result<(), Box<dyn Error>> {
    let mut args = std::env::args().skip(1);
    let mut config = match args.next().as_deref() {
        None => Config::default(),
        Some("--config") => {
            let file = args.next().ok_or("--config requires a JSON path")?;
            if fs::metadata(&file)?.len() > 65536 {
                return Err("configuration exceeds 64KB".into());
            }
            serde_json::from_slice(&fs::read(file)?)?
        }
        Some("--help") => {
            println!("robonav [--config FILE.json]\nReads Arena schema_version=1 scan JSON lines from stdin; emits LIO and black-white grid JSON lines.");
            return Ok(());
        }
        _ => return Err("usage: robonav [--config FILE.json]".into()),
    };
    if args.next().is_some() {
        return Err("unexpected arguments".into());
    }
    config.emit_denoise_evidence = std::env::var_os("ROBONAV_DENOISE_EVIDENCE").is_some();
    let mut pipeline = Pipeline::new(config)?;
    let mut input = BufReader::new(io::stdin().lock());
    let mut output = io::stdout().lock();
    loop {
        let mut line = Vec::new();
        (&mut input)
            .take(4 * 1024 * 1024 + 1)
            .read_until(b'\n', &mut line)?;
        if line.is_empty() {
            break;
        }
        if line.len() > 4 * 1024 * 1024 {
            return Err("input exceeds 4MB packet limit".into());
        }
        let result = serde_json::from_slice::<Packet>(&line)
            .map_err(|e| e.to_string())
            .and_then(|p| pipeline.process(p));
        match result {
            Ok(result) => serde_json::to_writer(&mut output, &result)?,
            Err(error) => {
                pipeline.reset();
                serde_json::to_writer(
                    &mut output,
                    &serde_json::json!({"schema_version":1,"state":"invalid_input","error":error,"grid":null}),
                )?;
            }
        }
        output.write_all(b"\n")?;
        output.flush()?;
    }
    Ok(())
}
fn main() {
    if let Err(e) = run() {
        eprintln!("robonav: {e}");
        std::process::exit(1);
    }
}
