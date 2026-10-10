#!/usr/bin/env node
'use strict';

const fs = require('fs');
const vm = require('vm');
const ids = /Object\.fromEntries\(\['([^']+(?:', '[^']+)*)'/.exec(
  fs.readFileSync(`${__dirname}/app.js`, 'utf8'))[1].split("', '");
const context2d = {setTransform() {}, clearRect() {}, fillRect() {}};
const element = () => ({
  value: '', style: {}, classList: {toggle() {}, remove() {}},
  addEventListener() {}, appendChild() {}, replaceChildren() {},
  getContext: () => context2d, getBoundingClientRect: () => ({width: 800, height: 600}),
});
const elements = Object.fromEntries(ids.map((id) => [id, element()]));
elements['map-status'].textContent = '';
const sandbox = {
  console, require, TextEncoder, TextDecoder, Uint8Array, Uint8ClampedArray, Map, Math, Number, Array, Object, JSON, Error, RegExp, Promise,
  document: {getElementById: (id) => elements[id], createElement: element, activeElement: {tagName: 'DIV'}},
  window: {addEventListener() {}, devicePixelRatio: 1}, location: {search: '?self-test'},
  localStorage: {getItem: () => '', setItem() {}}, sessionStorage: {getItem: () => '', setItem() {}}, ResizeObserver: class { observe() {} }, setInterval() {}, URLSearchParams,
};
vm.runInNewContext(fs.readFileSync(`${__dirname}/app.js`, 'utf8'), sandbox, {filename: 'app.js'});
if (elements['map-status'].textContent !== 'PGM、激光、Depth 与电量自检通过') throw new Error('web editor self-test did not pass');
console.log('web editor PGM, laser, depth and battery self-test passed');
