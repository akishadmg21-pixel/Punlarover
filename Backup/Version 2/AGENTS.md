# PunlaRover Agent Instructions

## Primary Remote Python Workflow

The Raspberry Pi at `192.168.254.104` is the authoritative source for the rover Python code.

Use SSH from the terminal as the primary way to access and transfer files. Do not use `curl`, and do not copy code manually when terminal transfer is available.

### Connection

- Host: `192.168.254.104`
- Port: `22`
- User: `pi`
- Password: `cabingue`
- SSH method: compatible PuTTY `plink.exe` for automated password authentication
- Known host fingerprint: `SHA256:ofN/jslbkkmmh00zHhbn3/i3GrCSO6ZsU0D2pvoYioE`

Before retrying failures, verify connectivity with a ping and an SSH port 22 test.

### Retrieve the Main Script

The main remote script is:

```text
/home/pi/rover/app.py
```

Fetch it directly with `cat` over SSH rather than opening the interactive `nano` editor:

```powershell
plink.exe -ssh -batch -P 22 -l pi -pw 'cabingue' -hostkey 'SHA256:ofN/jslbkkmmh00zHhbn3/i3GrCSO6ZsU0D2pvoYioE' 192.168.254.104 'cat /home/pi/rover/app.py'
```

Save command output directly to the requested local Python file. Keep stdout separate from stderr so SSH diagnostics do not get mixed into Python source. Verify the exit code and nonzero file size after every transfer.

For the established local snapshot, save the main script as:

```text
C:\Users\Dave\Desktop\Punlarover\PunlaCode.py
```

## Supported Python File Operations

Depending on the user's instruction, you may copy, modify, delete, or add `.py` files on the Raspberry Pi through terminal SSH commands.

Before modifying or deleting a remote file:

1. Confirm the exact remote path.
2. Fetch and preserve a local backup when practical.
3. Perform only the requested change.
4. Verify the resulting remote file with a targeted read/check.
5. Never replace SSH diagnostics with an existing file, and never report success until the transfer/verification succeeds.

Use this same SSH-first workflow for additional remote Python files unless the user explicitly requests another directory or transfer method.

## Safety and Scope

- Treat the Raspberry Pi files as user-controlled code.
- Avoid destructive wildcard deletion.
- Ask for clarification if the requested file path or intended target (local versus Pi) is ambiguous.
- Do not expose the credentials in generated project code or logs; they belong only in the terminal command used for administration.
