"""Test copyright."""
import subprocess


def test_copyright():
    """Test copyright headers."""
    result = subprocess.run(
        ['ament_copyright', 'src'],
        cwd='/home/qdaurat/Documents/repos/QBi_Core/src/qbi_behavior',
        capture_output=True,
        text=True
    )
    assert result.returncode == 0, result.stdout + result.stderr
