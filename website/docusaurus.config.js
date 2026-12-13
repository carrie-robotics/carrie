// @ts-check
const repo = 'https://github.com/carrie-robotics/carrie';

/** @type {import('@docusaurus/types').Config} */
const config = {
  title: 'Carrie',
  tagline: 'Mobile manipulator design notes',
  url: 'https://carrie-robotics.github.io',
  baseUrl: '/carrie/',
  favicon: 'img/wheel.svg',
  onBrokenLinks: 'throw',
  markdown: { hooks: { onBrokenMarkdownLinks: 'throw' } },
  presets: [
    [
      'classic',
      {
        docs: {
          path: '../docs',
          routeBasePath: '/',
          sidebarPath: require.resolve('./sidebars.js'),
          breadcrumbs: false,
        },
        blog: false,
        pages: false,
        theme: { customCss: require.resolve('./src/css/custom.css') },
      },
    ],
  ],
  themeConfig: {
    colorMode: { respectPrefersColorScheme: true },
    navbar: {
      logo: { alt: '', src: 'img/wheel.svg' },
      title: 'Carrie',
      items: [
        { type: 'docSidebar', sidebarId: 'design', label: 'Design', position: 'left' },
        { type: 'docSidebar', sidebarId: 'build', label: 'Build', position: 'left' },
        { href: repo + '/tree/main/hardware', label: 'Hardware', position: 'right' },
        { href: repo, label: 'GitHub', position: 'right' },
      ],
    },
  },
};

module.exports = config;
