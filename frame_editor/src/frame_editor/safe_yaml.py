#!/usr/bin/env python

import yaml


## Isolated YAML loader: like yaml.SafeLoader, but without the rosparam
## !radians / !degrees constructors, which evaluate arbitrary expressions.
## A subclass never mutates the shared SafeLoader registries.
class SafeFrameLoader(yaml.SafeLoader):

    _DANGEROUS_TAGS = ('!radians', '!degrees')

    def __init__(self, stream):
        super(SafeFrameLoader, self).__init__(stream)
        self.yaml_constructors = {
            tag: constructor
            for tag, constructor in yaml.SafeLoader.yaml_constructors.items()
            if tag not in self._DANGEROUS_TAGS
        }
        self.yaml_implicit_resolvers = {
            prefix: [(tag, pattern) for tag, pattern in resolvers
                     if tag not in self._DANGEROUS_TAGS]
            for prefix, resolvers in yaml.SafeLoader.yaml_implicit_resolvers.items()
        }

# eof
