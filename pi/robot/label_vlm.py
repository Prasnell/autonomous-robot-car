"""Swappable single-image VLM boundary. No robot or hardware access.

Adapters implement identity, synthetic, and generate(image_bytes, prompt, config).
The returned dictionary is the raw provider response; parsing is separate.
"""
import base64
import json
from pathlib import Path
import urllib.error
import urllib.request


class VLMError(Exception):
    """Safe error code only; never include HTTP bodies or request headers."""

    @property
    def http_status(self):
        code = str(self)
        return int(code[5:]) if code.startswith('http_') and code[5:].isdigit() else None

    @property
    def fatal(self):
        status = self.http_status
        return (status is not None and 400 <= status < 500 and status != 429) or str(self).startswith(('missing_', 'empty_'))

    @property
    def safe_message(self):
        return f'HTTP {self.http_status}: {self}' if self.http_status is not None else str(self)


def request_settings(config):
    endpoint = config['endpoint']
    if endpoint not in ('interactions', 'generateContent'):
        raise ValueError('endpoint_must_be_interactions_or_generateContent')
    field = config['thinking_field']
    if not isinstance(field, str) or not field or any(not p.isidentifier() for p in field.split('.')):
        raise ValueError('invalid_thinking_field')
    path = '/v1beta/interactions' if endpoint == 'interactions' else '/v1beta/models/' + config['model'] + ':generateContent'
    return {'endpoint': path, 'thinking_field': field, 'thinking_level': config['thinking_level']}


def request_body(image_bytes, prompt, config):
    request_settings(config)
    image = base64.b64encode(image_bytes).decode('ascii')
    if config['endpoint'] == 'interactions':
        body = {'model': config['model'], 'store': False,
                'input': [{'type': 'text', 'text': prompt},
                          {'type': 'image', 'mime_type': 'image/jpeg', 'data': image}],
                'generation_config': {'max_output_tokens': config['max_output_tokens']}}
    else:
        body = {'contents': [{'role': 'user', 'parts': [
            {'text': prompt}, {'inlineData': {'mimeType': 'image/jpeg', 'data': image}}]}],
            'generationConfig': {'responseMimeType': 'application/json',
                                 'maxOutputTokens': config['max_output_tokens']}}
    node = body
    keys = config['thinking_field'].split('.')
    for key in keys[:-1]:
        node = node.setdefault(key, {})
    level = config['thinking_level']
    node[keys[-1]] = level.upper() if config['endpoint'] == 'generateContent' else level.lower()
    return body


class GeminiVLM:
    synthetic = False

    def __init__(self, config):
        self.identity = config['model']
        self.key_path = Path.home() / 'robot_secrets/gemini_mapping_key'

    def generate(self, image_bytes, prompt, config):
        body = request_body(image_bytes, prompt, config)
        try:
            key = self.key_path.read_text().strip()
        except OSError:
            raise VLMError('missing_or_unreadable_gemini_mapping_key') from None
        if not key:
            raise VLMError('empty_gemini_mapping_key')
        req = urllib.request.Request(
            'https://generativelanguage.googleapis.com' + request_settings(config)['endpoint'],
            data=json.dumps(body).encode(), headers={'Content-Type': 'application/json', 'x-goog-api-key': key})
        try:
            with urllib.request.urlopen(req, timeout=config['timeout_s']) as response:
                return json.load(response)
        except urllib.error.HTTPError as exc:
            raise VLMError('http_' + str(exc.code)) from None
        except (OSError, ValueError):
            raise VLMError('transport_or_json_error') from None


class FakeVLM:
    """Canned, explicitly synthetic responses; suitable for offline integration tests."""
    synthetic = True
    identity = 'synthetic-canned-v1'

    def generate(self, image_bytes, prompt, config):
        if not image_bytes.startswith(b'\xff\xd8'):
            raise VLMError('not_jpeg')
        result = {'room': 'living room', 'landmarks': [
            {'point': [500, 500], 'label': 'digital piano', 'kind': 'fixed'},
            {'point': [600, 700], 'label': 'chairs', 'kind': 'movable'}]}
        return {'candidates': [{'content': {'parts': [{'text': json.dumps(result)}]}}],
                'usageMetadata': {'promptTokenCount': 0, 'candidatesTokenCount': 0, 'thoughtsTokenCount': 0}}
