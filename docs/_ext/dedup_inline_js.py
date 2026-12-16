"""Remove duplicated inline ``<script>`` tags from each HTML page.

Sphinx 7.4 registers an inline script (one added with
``app.add_js_file(None, body=...)``) twice when the call happens after the
builder is initialised: once with ``filename=None`` from
``Sphinx.add_js_file`` and once with ``filename=''`` from
``StandaloneHTMLBuilder.prepare_writing``. The two entries do not compare
equal, so both are written. For sphinx-thebe this declares
``const THEBE_JS_URL`` twice and the browser throws
``SyntaxError: Identifier 'THEBE_JS_URL' has already been declared``.
"""


def _asset_key(asset):
    """Return a key that treats ``None`` and ``''`` filenames as equal.

    Parameters
    ----------
    asset : sphinx.builders.html._assets._JavaScript
        A script entry of the page.

    Returns
    -------
    tuple
        Filename, priority and sorted attributes of the entry.
    """
    return (
        asset.filename or '',
        asset.priority,
        tuple(sorted(asset.attributes.items())),
    )


def dedup_script_files(app, pagename, templatename, context, doctree):
    """Drop repeated script entries from the page context in place.

    Parameters
    ----------
    app : sphinx.application.Sphinx
        The Sphinx application.
    pagename : str
        Name of the page being written.
    templatename : str
        Template used for the page.
    context : dict
        Template context; its ``script_files`` list is edited in place.
    doctree : docutils.nodes.document or None
        Doctree of the page.
    """
    script_files = context.get('script_files')
    if not isinstance(script_files, list):
        return
    seen = set()
    unique = []
    for asset in script_files:
        key = _asset_key(asset)
        if key in seen:
            continue
        seen.add(key)
        unique.append(asset)
    script_files[:] = unique


def setup(app):
    """Register the extension.

    Parameters
    ----------
    app : sphinx.application.Sphinx
        The Sphinx application.

    Returns
    -------
    dict
        Extension metadata.
    """
    app.connect('html-page-context', dedup_script_files)
    return {'parallel_read_safe': True, 'parallel_write_safe': True}
