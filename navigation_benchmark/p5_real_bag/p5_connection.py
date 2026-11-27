"""SSH connection using existing UI credentials; never logs secrets or starts UI."""
import hashlib
import json
import os
from pathlib import Path
import paramiko

ROOT = Path(__file__).resolve().parents[2]


def connect(options=None):
    if options is None:
        options = json.loads((ROOT/'host_ui/config.json').read_text(encoding='utf-8'))['link']['options']
    host, user = options['host'], options['username']
    password = os.environ.get('HOST_UI_SSH_PASSWORD')
    if password is None:
        import win32cred
        identity = hashlib.sha256((user+'@'+host).encode()).hexdigest()
        blob = win32cred.CredRead('Lite2HostUI/SSH/'+identity, win32cred.CRED_TYPE_GENERIC)['CredentialBlob']
        password = blob.decode('utf-16-le') if isinstance(blob,bytes) else blob
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    if options.get('known_hosts'):
        client.load_host_keys(options['known_hosts'])
        client.set_missing_host_key_policy(paramiko.RejectPolicy())
    else:
        client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    client.connect(host,port=options.get('ssh_port',22),username=user,password=password,
                   timeout=8,auth_timeout=8,banner_timeout=8)
    return client

