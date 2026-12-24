//! The request loop: one Tcl connection, one session, frames in -> frames
//! out (ported verbatim from rcad-draw).

use std::io::{BufRead, BufReader, Write};
use std::net::TcpListener;

use crate::protocol::{escape, unescape};
use crate::registry::Registry;
use crate::session::Session;

pub(crate) const RESET_SESSION_COMMAND: &str = "__ocad_reset_session";

pub struct Server {
    registry: Registry,
}

impl Server {
    pub fn new(registry: Registry) -> Self {
        Server { registry }
    }

    /// Accepts the single tclsh connection and serves it until the peer
    /// closes (the runner writes the whole driver script and closes stdin,
    /// so EOF means the script has finished).
    pub fn serve(self, listener: TcpListener) -> std::io::Result<()> {
        let (stream, peer) = listener.accept()?;
        eprintln!("ocad-draw: tclsh connected from {peer}");
        let mut writer = stream.try_clone()?;
        let mut reader = BufReader::new(stream);
        let mut session = Session::new();

        loop {
            let mut header = String::new();
            if reader.read_line(&mut header)? == 0 {
                break;
            }
            let header = header.trim_end_matches(['\r', '\n']);
            // Alias frame (prelude `upvar` wrapper): mirror the Tcl link so
            // drawable lookups follow the reference variable semantics.
            if let Some(rest) = header.strip_prefix("A ") {
                let parsed =
                    rest.split_once(' ')
                        .and_then(|(a, b)| match (unescape(a), unescape(b)) {
                            (Ok(local), Ok(other)) => Some((local, other)),
                            _ => None,
                        });
                match parsed {
                    Some((local, other)) => {
                        session.aliases.insert(local, other);
                    }
                    None => {
                        reply(&mut writer, "err", "bad alias frame", "")?;
                    }
                }
                continue;
            }
            let argc: usize = match header
                .strip_prefix("C ")
                .and_then(|n| n.trim().parse().ok())
            {
                Some(n) => n,
                None => {
                    reply(
                        &mut writer,
                        "err",
                        &format!("bad frame header {header:?}"),
                        "",
                    )?;
                    continue;
                }
            };
            let mut argv: Vec<String> = Vec::with_capacity(argc);
            for _ in 0..argc {
                let mut line = String::new();
                if reader.read_line(&mut line)? == 0 {
                    return Ok(());
                }
                let payload = line.trim_end_matches(['\r', '\n']);
                argv.push(
                    unescape(payload)
                        .map_err(|e| std::io::Error::new(std::io::ErrorKind::InvalidData, e))?,
                );
            }

            if std::env::var_os("OCAD_DRAW_TRACE").is_some() {
                eprintln!("ocad-draw: frame argv={argv:?}");
            }
            if argv.len() == 1 && argv[0] == RESET_SESSION_COMMAND {
                session = Session::new();
                reply(&mut writer, "ok", "", "")?;
                continue;
            }
            let (status, result) = dispatch(&self.registry, &mut session, &argv);
            // The handler's cout channel rides the reply's output line,
            // which the prelude emits with `puts -nonewline`.
            let output = std::mem::take(&mut session.out);
            reply(&mut writer, status, &result, &output)?;
        }
        Ok(())
    }
}

fn dispatch(registry: &Registry, session: &mut Session, argv: &[String]) -> (&'static str, String) {
    let Some(name) = argv.first() else {
        return ("err", "empty command frame".to_string());
    };
    let Some(cmd) = registry.get(name) else {
        return ("err", format!("unknown command \"{name}\""));
    };
    let args = &argv[1..];
    // The reference interpretor wraps every command in a catch of its
    // failure type that turns the raise into `TCL_ERROR` with the
    // result "An exception was caught <what>"; the DRAW test harness then
    // reports the case as an exception instead of dying.  A Rust panic is
    // this runtime's equivalent raise, so it takes the same exit — an
    // aborted sweep would hide every later case's verdict and misreport
    // an engine raise as a runtime crash.
    let outcome = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        (cmd.handler)(session, args)
    }));
    match outcome {
        Ok(Ok(result)) => ("ok", result),
        Ok(Err(message)) => ("err", message),
        Err(payload) => {
            let what = panic_message(&payload);
            ("err", format!("An exception was caught {what}"))
        }
    }
}

/// The failure text of a panic payload (`&str` / `String`).
fn panic_message(payload: &(dyn std::any::Any + Send)) -> String {
    if let Some(s) = payload.downcast_ref::<&str>() {
        (*s).to_string()
    } else if let Some(s) = payload.downcast_ref::<String>() {
        s.clone()
    } else {
        "unknown panic".to_string()
    }
}

fn reply(writer: &mut impl Write, status: &str, result: &str, output: &str) -> std::io::Result<()> {
    writeln!(writer, "R {status}")?;
    writeln!(writer, "{}", escape(result))?;
    writeln!(writer, "{}", escape(output))?;
    writer.flush()
}
