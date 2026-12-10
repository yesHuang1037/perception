"""The full input-gate contract also holds with no prior or obstacle classifier."""
import importlib.util
from pathlib import Path

spec = importlib.util.spec_from_file_location(
    'dynamic_pipeline_contract', Path(__file__).with_name('test_dynamic_pipeline.py'))
pipeline = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pipeline)


def generate_test_description():
    return pipeline.create_test_description(difference_enabled=False)


class TestDisabledPipeline(pipeline.TestDynamicPipeline):
    difference_enabled = False
