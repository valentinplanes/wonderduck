use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixListener;
use std::process::{Command, Output};
use std::thread;
use std::time::{Duration, Instant};

use serde_json::{Value, json};

fn run_robot(listener: &UnixListener, args: &[&str], method: &str, result: &Value) -> Output {
    let address = listener.local_addr().unwrap();
    thread::scope(|scope| {
        let server = scope.spawn(|| {
            let deadline = Instant::now() + Duration::from_secs(5);
            let mut stream = loop {
                match listener.accept() {
                    Ok((stream, _)) => break stream,
                    Err(error)
                        if error.kind() == std::io::ErrorKind::WouldBlock
                            && Instant::now() < deadline =>
                    {
                        thread::sleep(Duration::from_millis(5));
                    }
                    Err(error) => panic!("waiting for robotctl to connect: {error}"),
                }
            };
            // macOS hands the accepted socket the listener's non-blocking mode; Linux does not.
            stream.set_nonblocking(false).unwrap();
            stream
                .set_read_timeout(Some(Duration::from_secs(5)))
                .unwrap();
            let reader = BufReader::new(stream.try_clone().unwrap());
            let mut lines = reader.lines();
            for (expected, reply) in [
                ("hello", json!({"api_version": duck_ipc_proto::API_VERSION})),
                (method, result.clone()),
            ] {
                let req: Value = serde_json::from_str(&lines.next().unwrap().unwrap()).unwrap();
                assert_eq!(req["method"], expected);
                if expected == "robot.rebootMotors" {
                    assert_eq!(req["params"]["ids"], json!([10, 11]));
                }
                let response = json!({"jsonrpc": "2.0", "id": req["id"], "result": reply});
                writeln!(stream, "{response}").unwrap();
            }
        });
        let output = Command::new(env!("CARGO_BIN_EXE_robotctl"))
            .arg("--robot-socket")
            .arg(address.as_pathname().unwrap())
            .arg("robot")
            .args(args)
            .output()
            .unwrap();
        server.join().unwrap();
        output
    })
}

#[test]
fn robot_results_preserve_exit_status_and_output_format() {
    let socket =
        std::env::temp_dir().join(format!("wd-robotctl-results-{}.sock", std::process::id()));
    let listener = UnixListener::bind(&socket).unwrap();
    listener.set_nonblocking(true).unwrap();
    let reason = "HX 舵机不支持重启";

    for (args, method, reply, code, expected_text) in [
        (
            vec!["reboot-motors", "10", "11"],
            "robot.rebootMotors",
            json!({"accepted": false, "reason": reason}),
            5,
            "",
        ),
        (
            vec!["reboot-motors", "10", "11"],
            "robot.rebootMotors",
            json!({"accepted": true}),
            0,
            "rebooting servos [10, 11]",
        ),
        (
            vec!["mode"],
            "robot.mode",
            json!({"mode": "walk"}),
            0,
            "walk",
        ),
        (
            vec!["look", "1", "0", "0"],
            "robot.look",
            json!({"head": {"neck_pitch": 0.0, "head_pitch": 0.1, "head_yaw": 0.0, "head_roll": 0.0}, "clamped": false}),
            0,
            "head_pitch +0.10",
        ),
    ] {
        for json in [false, true] {
            let mut args = args.clone();
            if json {
                args.push("--json");
            }
            let output = run_robot(&listener, &args, method, &reply);
            assert_eq!(output.status.code(), Some(code), "{args:?} {output:?}");
            if json {
                assert_eq!(
                    serde_json::from_slice::<Value>(&output.stdout).unwrap(),
                    reply
                );
            } else if code == 0 {
                assert!(
                    String::from_utf8(output.stdout)
                        .unwrap()
                        .contains(expected_text)
                );
            } else {
                assert!(output.stdout.is_empty());
            }
            if code == 5 {
                assert!(String::from_utf8(output.stderr).unwrap().contains(reason));
            }
        }
    }
    std::fs::remove_file(socket).unwrap();
}
