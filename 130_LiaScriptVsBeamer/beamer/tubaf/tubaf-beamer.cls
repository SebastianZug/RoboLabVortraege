\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{tubaf-beamer}[2024-04-18 TUBAF class for presentation slides (based on beamer) by Max Weiner]

\DeclareKeys[tubaf-beamer]{%
    title-dark.if = @tubaf@beamer@title@dark,
    title-dark.usage = preamble,
    title-graphic-opacity.store = \tubaf@beamer@title@graphic@opacity,
    title-graphic-opacity.usage = preamble,
    foot-trapezoid.if = @tubaf@beamer@foot@trapezoid,
    foot-trapezoid.usage = preamble,
    foot-trapezoid-opacity.store = \tubaf@beamer@foot@trapezoid@opacity,
    foot-trapezoid-opacity.usage = preamble,
    color-primary.store = \tubaf@beamer@color@primary,
    color-primary.usage = preamble,
    color-secondary.store = \tubaf@beamer@color@secondary,
    color-secondary.usage = preamble,
    color-tertiary.store = \tubaf@beamer@color@tertiary,
    color-tertiary.usage = preamble,
}

\SetKeys[tubaf-beamer]{
    title-dark=false,
    title-graphic-opacity=0.6,
    foot-trapezoid=false,
    foot-trapezoid-opacity=0.15,
    color-primary=tubaf-primary,
    color-secondary=tubaf-accent-red6,
    color-tertiary=tubaf-accent-blue1,
}

\DeclareUnknownKeyHandler[tubaf-beamer]{%
    \PassOptionsToClass{\CurrentOption}{beamer}
}

\ProcessKeyOptions[tubaf-beamer]

\LoadClass[aspectratio=169]{beamer}

\RequirePackage{scrbase}
\RequirePackage{graphicx}
\RequirePackage{xcolor}
\RequirePackage{tikz}
\usetikzlibrary{calc}
\usetikzlibrary{backgrounds}
\RequirePackage[normalem]{ulem}
\RequirePackage{scrbase}
\RequirePackage{tubaf-logo}
\RequirePackage{tubaf-trapezoid}
\RequirePackage{fancybox}
\RequirePackage{tabularray}
\UseTblrLibrary{booktabs}

\AddToHook{begindocument/before}{
    \setbeamercolor*{palette primary}{fg=\tubaf@beamer@color@primary}
    \setbeamercolor*{palette secondary}{fg=\tubaf@beamer@color@secondary}
    \setbeamercolor*{palette tertiary}{fg=\tubaf@beamer@color@tertiary}
}

\setbeamercolor*{background}{parent=palette primary}
\setbeamercolor*{footline}{parent=palette primary}
\setbeamercolor*{structure}{parent=palette primary}
\setbeamercolor*{alerted text}{parent=palette secondary}
\setbeamercolor*{example text}{parent=palette tertiary}
\setbeamercolor*{separation line}{parent=palette primary}

\setbeamercolor*{block title}{fg=white,bg=palette primary.fg,use=palette primary}
\setbeamercolor*{block body}{bg=block title.bg!15!white,use=block title}
\setbeamercolor*{block title alerted}{fg=white,bg=palette secondary.fg,use=palette secondary}
\setbeamercolor*{block body alerted}{bg=block title alerted.bg!15!white,use=block title alerted}
\setbeamercolor*{block title example}{fg=white,bg=palette tertiary.fg,use=palette tertiary}
\setbeamercolor*{block body example}{bg=block title example.bg!25!white,use=block title example}

\setbeamerfont{block title simple}{series=\bfseries, parent=block title}
\setbeamercolor*{block title simple}{fg=block title.bg,bg=,use=block title}
\setbeamercolor*{block body simple}{parent=block body}

\defbeamertemplate{block  begin}{simple}[1][]
{
    \par\vskip\medskipamount%
    \beamercolorbox[colsep*=.75ex,vmode,#1]{block body simple}%
    {\usebeamerfont*{block title simple}\usebeamercolor{block title simple}\color{fg}\insertblocktitle}%
    {\parskip0pt\par\vskip\smallskipamount}%
    \nointerlineskip%
    \usebeamerfont{block body simple}%
    \vskip-.25ex\vbox{}%
}
\defbeamertemplate{block end}{simple}{\endbeamercolorbox\vskip\smallskipamount}

\setbeamerfont{block title alerted simple}{series=\bfseries, parent=block title alerted}
\setbeamercolor*{block title alerted simple}{fg=block title alerted.bg,bg=,use=block title alerted}
\setbeamercolor*{block body alerted simple}{parent=block body alerted}

\defbeamertemplate{block alerted begin}{simple}[1][]
{
    \par\vskip\medskipamount%
    \beamercolorbox[colsep*=.75ex,vmode,#1]{block body alerted simple}%
    {\usebeamerfont*{block title alerted simple}\usebeamercolor{block title alerted simple}\color{fg}\insertblocktitle}%
    {\parskip0pt\par\vskip\smallskipamount}%
    \nointerlineskip%
    \usebeamerfont{block body alerted simple}%
    \vskip-.25ex\vbox{}%
}
\defbeamertemplate{block alerted end}{simple}{\endbeamercolorbox\vskip\smallskipamount}

\setbeamerfont{block title example simple}{series=\bfseries, parent=block title example}
\setbeamercolor*{block title example simple}{fg=block title example.bg,bg=,use=block title example}
\setbeamercolor*{block body example simple}{parent=block body example}

\defbeamertemplate{block example begin}{simple}[1][]
{
    \par\vskip\medskipamount%
    \beamercolorbox[colsep*=.75ex,vmode,#1]{block body example simple}%
    {\usebeamerfont*{block title example simple}\usebeamercolor{block title example simple}\color{fg}\insertblocktitle}%
    {\parskip0pt\par\vskip\smallskipamount}%
    \nointerlineskip%
    \usebeamerfont{block body example simple}%
    \vskip-.25ex\vbox{}%
}
\defbeamertemplate{block example end}{simple}{\endbeamercolorbox\vskip\smallskipamount}

\setbeamerfont{block title rules}{series=\bfseries, parent=block title}
\setbeamercolor*{block title rules}{fg=block title.bg, bg=, use=block title}
\setbeamercolor*{block body rules}{fg=,bg=, parent=block body}
\setbeamercolor*{block rules}{bg=block title rules.fg, use=block title rules}

\defbeamertemplate{block begin}{rules}[1][]
{
    \par\vskip\medskipamount%
    \beamercolorbox[colsep*=.75ex,vmode,#1]{block body rules}%
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px]{block rules}
    \end{beamercolorbox}\noframebreak%
    {\usebeamerfont*{block title rules}\usebeamercolor{block title rules}\color{fg}\noframebreak\insertblocktitle}\noframebreak%
    {\parskip0pt\par\vskip\smallskipamount}%
    \nointerlineskip%
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px]{block rules}
    \end{beamercolorbox}\noframebreak%
    {\parskip0pt\par}%
    \nointerlineskip%
    \usebeamerfont{block body}%
    \vskip-.25ex\vbox{}%
}
\defbeamertemplate{block end}{rules}[1][]{
    \vskip\smallskipamount
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px,#1]{block rules}
    \end{beamercolorbox}
    \endbeamercolorbox\nointerlineskip\noframebreak
    \vskip\smallskipamount
}

\setbeamerfont{block title alerted rules}{series=\bfseries, parent=block title alerted}
\setbeamercolor*{block title alerted rules}{fg=block title alerted.bg, bg=, use=block title alerted}
\setbeamercolor*{block body alerted rules}{fg=,bg=, parent=block body alerted}
\setbeamercolor*{block rules alerted}{bg=block title alerted rules.fg, use=block title alerted rules}

\defbeamertemplate{block alerted begin}{rules}[1][]
{
    \par\vskip\medskipamount%
    \beamercolorbox[colsep*=.75ex,vmode,#1]{block body alerted rules}%
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px]{block rules alerted}
    \end{beamercolorbox}\noframebreak%
    {\usebeamerfont*{block title alerted rules}\usebeamercolor{block title alerted rules}\color{fg}\noframebreak\insertblocktitle}\noframebreak%
    {\parskip0pt\par\vskip\smallskipamount}%
    \nointerlineskip%
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px]{block rules alerted}
    \end{beamercolorbox}\noframebreak%
    {\parskip0pt\par}%
    \nointerlineskip%
    \usebeamerfont{block body alerted}%
    \vskip-.25ex\vbox{}%
}
\defbeamertemplate{block alerted end}{rules}[1][]{
    \vskip\smallskipamount
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px,#1]{block rules alerted}
    \end{beamercolorbox}
    \endbeamercolorbox\nointerlineskip\noframebreak
    \vskip\smallskipamount
}

\setbeamerfont{block title example rules}{series=\bfseries, parent=block title example}
\setbeamercolor*{block title example rules}{fg=block title example.bg, bg=, use=block title example}
\setbeamercolor*{block body example rules}{fg=,bg=, parent=block body example}
\setbeamercolor*{block rules example}{bg=block title example rules.fg, use=block title example rules}

\defbeamertemplate{block example begin}{rules}[1][]
{
    \par\vskip\medskipamount%
    \beamercolorbox[colsep*=.75ex,vmode,#1]{block body example rules}%
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px]{block rules example}
    \end{beamercolorbox}\noframebreak%
    {\usebeamerfont*{block title example rules}\usebeamercolor{block title example rules}\color{fg}\noframebreak\insertblocktitle}\noframebreak%
    {\parskip0pt\par\vskip\smallskipamount}%
    \nointerlineskip%
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px]{block rules example}
    \end{beamercolorbox}\noframebreak%
    {\parskip0pt\par}%
    \nointerlineskip%
    \usebeamerfont{block body example}%
    \vskip-.25ex\vbox{}%
}
\defbeamertemplate{block example end}{rules}[1][]{
    \vskip\smallskipamount
    \begin{beamercolorbox}[colsep*=.75ex,ht=1pt,dp=0px,#1]{block rules example}
    \end{beamercolorbox}
    \endbeamercolorbox\nointerlineskip\noframebreak
    \vskip\smallskipamount
}

\newcommand{\speaker}[1]{\underline{#1}}
\renewcommand{\and}{\unskip, }
\Ifnotundefined{beamer@andtitle}{\renewcommand{\beamer@andtitle}{\unskip, }}{}

\newcommand{\makeclosing}{\usebeamertemplate{closing page}}

\providecaptionname{english}{\tubaf@closing}{Thank you for your attention!}
\providecaptionname{ngerman}{\tubaf@closing}{Vielen Dank für Ihre Aufmerksamkeit!}

\newcommand{\closing}[1]{\renewcaptionname{\languagename}{\tubaf@closing}{#1}}

\providecaptionname{english}{\tubaf@contact}{%
    Technical University Bergakademie Freiberg\\
    Akademiestraße 6\\
    09599 Freiberg
}
\providecaptionname{ngerman}{\tubaf@contact}{%
    Technische Universität Bergakademie Freiberg\\
    Akademiestraße 6\\
    09599 Freiberg
}

\newcommand{\contact}[1]{\renewcaptionname{\languagename}{\tubaf@contact}{#1}}

\NewDocumentCommand\footreference{O{flush center} m}{%
    \begin{tikzpicture}[remember picture, overlay]
        \iftubaf@beamer@framenofoottext
        \node[
            anchor=south,
            align=#1,
            inner sep=\footspace,
            text width={\dimexpr\paperwidth-\Gm@lmargin-\Gm@lmargin-2\footspace\relax},
            color=fg,
            font=\usebeamerfont{footreference}
        ] at (current page.south) {#2};
        \else
        \node[
            anchor=south,
            align=#1,
            inner sep=\footspace,
            text width={\dimexpr\paperwidth-\Gm@lmargin-\Gm@lmargin\relax},
            color=fg,
            font=\usebeamerfont{footreference}
        ] at ($(current page.south) + (0,\footsize)$) {#2};
        \fi
        \usebeamercolor{footreference}
    \end{tikzpicture}
}
\let\footref\footreference

\NewDocumentCommand\sidereference{O{flush center} m}{%
    \begin{tikzpicture}[remember picture, overlay]
        \usebeamercolor{sidereference}
        \node[
            anchor=south,
            align=#1,
            rotate=90,
            inner sep=\footspace,
            text width={\dimexpr\paperheight-2\footsize\relax},
            color=fg,
            font=\usebeamerfont{sidereference}
        ] at (current page.east) {#2};
    \end{tikzpicture}
}
\let\sideref\sidereference

\newlength{\logoheadsize}
\setlength{\logoheadsize}{1.5cm}

\newlength{\logoheadmargin}
\setlength{\logoheadmargin}{0.5cm}

\setbeamercolor{title page}{parent=titlelike}
\setbeamercolor{title foot}{use=title page, fg=title page.bg, bg=title page.fg}
\if@tubaf@beamer@title@dark
\setbeamercolor{title background}{parent=title page, bg=black}
\setbeamercolor{title head}{parent=title foot}
\setbeamertemplate{title logo primary}{\resizebox{!}{\logoheadsize}{\tubaflogowhite}}
\setbeamertemplate{title logo secondary}{\insertlogo[white]{\logoheadsize}}
\else
\setbeamercolor{title background}{parent=title page, bg=white}
\setbeamercolor{title head}{parent=title page}
\setbeamertemplate{title logo primary}{\resizebox{!}{\logoheadsize}{\tubaflogo}}
\setbeamertemplate{title logo secondary}{\insertlogo{\logoheadsize}}
\fi

\ProcessOptionsBeamer

\newlength{\footsize}
\newlength{\footspace}
\newlength{\foottrapezoidmargin}

\newlength{\titlefootsize}
\setlength{\titlefootsize}{2.5cm}

\newlength{\closingfootsize}
\setlength{\closingfootsize}{4cm}

\setbeamertemplate{navigation symbols}{}
\setbeamertemplate{section in toc}{\usebeamercolor[fg]{local structure}\inserttocsectionnumber. \usebeamercolor[fg]{normal text}\inserttocsection}

\setbeamersize{description width=0mm}
\setlength{\leftmargini}{0.5cm}
\setlength{\leftmarginii}{0.5cm}
\setlength{\leftmarginiii}{0.5cm}

\setbeamerfont{itemize/enumerate body}{size=\normalsize}
\setbeamerfont{itemize/enumerate subbody}{size=\normalsize}
\setbeamerfont{itemize/enumerate subsubbody}{size=\normalsize}
\setbeamerfont{footline}{size=\tiny}
\setbeamertemplate{page number in head/foot}[framenumber]
\setbeamerfont{page number in head/foot}{size=\normalsize}
\setbeamerfont{closing}{parent=title}
\setbeamerfont{contact}{parent=author, size=\small}

\setbeamertemplate{itemize item}{\tikz{\usebeamercolor{local structure}\useasboundingbox (-0.1em,-0.3em) rectangle(0.1em,0.3em);\fill[color=fg] (0,0) circle(0.1em)}}
\setbeamertemplate{itemize subitem}{\tikz{\usebeamercolor{local structure}\useasboundingbox (-0.1em,-0.3em) rectangle(0.1em,0.3em);\fill[color=fg] (0,0) circle(0.1em)}}
\setbeamertemplate{itemize subsubitem}{\tikz{\usebeamercolor{local structure}\useasboundingbox (-0.1em,-0.3em) rectangle(0.1em,0.3em);\fill[color=fg] (0,0) circle(0.1em)}}

\setbeamertemplate{bibliography item}{}
\setbeamercolor*{bibliography entry author}{}
\setbeamercolor*{bibliography entry title}{}
\setbeamercolor*{bibliography entry location}{}
\setbeamercolor*{bibliography entry note}{}

\setbeamertemplate{sidebar right}{}

\setbeamertemplate{title background}{
    \draw[fill=bg] (current page.south west) rectangle(current page.north east);
    \ifx\inserttitlegraphic\empty\else
    \node[
        anchor=center,
        text opacity=\tubaf@beamer@title@graphic@opacity,
        fill=bg
    ] at (current page.center) {\resizebox{1.01\paperwidth}{!}{\inserttitlegraphic}};
    \fi
    \tubaftrapezoidbottom[fill=fg]{\titlefootsize}
}

\setbeamertemplate{title head}{
    \ifx\inserttitle\empty\else
    \node[
        anchor=north west,
        align=flush left,
        color=fg,
        font=\usebeamerfont{title},
        name=title title,
        inner xsep=\Gm@lmargin,
        text width={\dimexpr1\paperwidth-\Gm@lmargin-\Gm@lmargin\relax}
    ] at (title head) {\inserttitle};
    \coordinate(title head) at (title title.south west);
    \fi
    \ifx\insertsubtitle\empty\else
    \node[
        anchor=north west,
        align=flush left,
        color=fg,
        font=\usebeamerfont{subtitle},
        name=title subtitle,
        inner xsep=\Gm@lmargin,
        text width={\dimexpr1\paperwidth-\Gm@lmargin-\Gm@lmargin\relax}
    ] at (title head) {\insertsubtitle};
    \coordinate(title head) at (title subtitle.south west);
    \fi
}

\setbeamertemplate{title foot}{
    \ifx\insertdate\empty\else
    \node[
        anchor=south west,
        align=flush left,
        color=fg,
        font=\usebeamerfont{date},
        name=title date,
        inner xsep=\Gm@lmargin,
        text width={\dimexpr1\paperwidth-\Gm@lmargin-\Gm@lmargin\relax}
    ] at (title foot) {\insertdate};
    \coordinate(title foot) at (title date.north west);
    \fi
    \ifx\insertinstitute\empty\else
    \node[
        anchor=south west,
        align=flush left,
        color=fg,
        font=\usebeamerfont{institute},
        name=title institute,
        inner xsep=\Gm@lmargin,
        text width={\dimexpr1\paperwidth-\Gm@lmargin-\Gm@lmargin\relax}
    ] at (title foot) {\insertinstitute};
    \coordinate(title foot) at (title institute.north west);
    \fi
    \ifx\insertauthor\empty\else
    \node[
        anchor=south west,
        align=flush left,
        color=fg,
        font=\usebeamerfont{author},
        name=title author,
        inner xsep=\Gm@lmargin,
        text width={\dimexpr1\paperwidth-\Gm@lmargin-\Gm@lmargin\relax}
    ] at (title foot) {\insertauthor};
    \coordinate(title foot) at (title author.north west);
    \fi
}

\setbeamerfont{title}{size=\LARGE}
\setbeamerfont{institute}{size=\normalsize}

\setbeamertemplate{title page}{
    \begin{tikzpicture}[remember picture, overlay]
        \useasboundingbox (current page.south west) rectangle(current page.north east);

        \node[
            anchor=north west,
            inner sep=\logoheadmargin,
            text width={\dimexpr\paperwidth-2\logoheadmargin\relax},
            align=flush left,
            name=title logos,
            execute at begin node = \setlength{\lineskip}{0.2\logoheadsize}
        ] at (current page.north west) {\usebeamertemplate{title logo primary} \hfill \usebeamertemplate{title logo secondary}};

        \coordinate(title head) at (title logos.south west);
        \usebeamertemplate*{title head}
        \coordinate(title foot) at ($(current page.south west) + (0, 1ex)$);
        \usebeamertemplate*{title foot}

        \begin{scope}[on background layer]
            \usebeamertemplate*{title background}
        \end{scope}
    \end{tikzpicture}
}

\setbeamerfont{section title}{size=\Large}

\setbeamertemplate{section page}{
    \begin{tikzpicture}[remember picture, overlay]
        \usebeamercolor{section title}
        \node[
            anchor=south west,
            font=\usebeamerfont{section title},
            color=fg
        ] at ($(current page.west) + (\Gm@lmargin, 0)$) {\insertsection};

        \usebeamercolor{separation line}
        \draw[color=fg] ($(current page.west) + (\Gm@lmargin, 0)$) -- ($(current page.east) - (\Gm@rmargin, 0)$);
    \end{tikzpicture}
}

\setbeamerfont{subsection title}{size=\normalsize}
\setbeamercolor{subsection title}{fg=black}

\setbeamertemplate{subsection page}{
    \begin{tikzpicture}[remember picture, overlay]
        \usebeamercolor{section title}
        \node[
            anchor=south west,
            font=\usebeamerfont{section title},
            color=fg
        ] at ($(current page.west) + (\Gm@lmargin, 0)$) {\insertsection};

        \usebeamercolor{subsection title}
        \node[
            anchor=north west,
            font=\usebeamerfont{subsection title},
            color=fg
        ] at ($(current page.west) + (\Gm@lmargin, 0)$) {\insertsubsection};

        \usebeamercolor{separation line}
        \draw[color=fg] ($(current page.west) + (\Gm@lmargin, 0)$) -- ($(current page.east) - (\Gm@rmargin, 0)$);
    \end{tikzpicture}
}

% do not use \insert... commands here as their result is not breakable
\defbeamertemplate{foottext}{author-title}{\beamer@shortauthor \\ \beamer@shorttitle}
\defbeamertemplate{foottext}{author}{\beamer@shortauthor}
\defbeamertemplate{foottext}{title}{\beamer@shorttitle}
\defbeamertemplate{foottext}{empty}{}

\defbeamertemplatealias{foottext}{default}{author-title}
\setbeamertemplate{foottext}[default]

\setbeamerfont{footreference}{size=\tiny}
\setbeamercolor{footreference}{fg=darkgray}
\setbeamerfont{sidereference}{size=\tiny}
\setbeamercolor{sidereference}{fg=darkgray}

\newif\iftubaf@beamer@framenofoottext\tubaf@beamer@framenofoottextfalse
\define@key{beamerframe}{nofoottext}[true]{
    \tubaf@beamer@framenofoottexttrue
}

\apptocmd{\beamer@reseteecodes}{%
    \tubaf@beamer@framenofoottextfalse
}{}{}

\defbeamertemplate{footline}{large}[1][10mm]{
    \let\tubaf@beamer@oldspeaker\speaker
    \let\speaker\relax
    \vspace{\footsize}
    \begin{tikzpicture}[remember picture, overlay]
        \useasboundingbox (current page.south west) rectangle ($(current page.south east) + (0,\footsize)$);
        \usebeamercolor{page number in head/foot}
        \node[anchor=north east, inner sep=\footspace, font=\usebeamerfont{page number in head/foot}, color=fg] at ($(current page.south west) + (\Gm@lmargin,\footsize)$) {\usebeamertemplate{page number in head/foot}};
        \usebeamercolor{footline}
        \coordinate (footvbar south) at (\Gm@lmargin, 0);
        \coordinate (footvbar north) at (\Gm@lmargin, \footsize);
        \draw[color=fg] (footvbar south) -- (footvbar north);

        \node[anchor=south east, inner sep=\footspace, name=footseal] at (current page.south east) {\resizebox{!}{\dimexpr\footsize-\footspace\relax}{\tubafsignet}};
        \iftubaf@beamer@framenofoottext\else
        \node[anchor=south east, inner ysep=\footspace, name=footlogo] at (footseal.south west) {\insertlogo[default][\hspace{\footspace}]{\dimexpr\footsize-\footspace\relax}};
        \draw let \p{foottext west} = (footvbar south), \p{foottext east} = (footlogo.south west) in node [
            anchor=north west,
            align=flush left,
            font=\usebeamerfont{footline},
            text width = {\dimexpr \x{foottext east} - \x{foottext west} - 2\footspace \relax},
            inner sep=\footspace,
            color=fg,
        ] at (footvbar north) {\usebeamertemplate{foottext}};
        \fi
    \end{tikzpicture}
    \let\speaker\tubaf@beamer@oldspeaker
}
[action]
{
    \setlength{\footsize}{#1}
    \setlength{\footspace}{1.5mm}
    \setlength{\foottrapezoidmargin}{2mm}
}

\defbeamertemplate{footline}{small}[1][5mm]{
    \let\tubaf@beamer@oldspeaker\speaker
    \let\speaker\relax
    \vspace{\footsize}
    \begin{tikzpicture}[remember picture, overlay]
        \useasboundingbox (current page.south west) rectangle ($(current page.south east) + (0,\footsize)$);
        \usebeamercolor{page number in head/foot}
        \node[anchor=north east, inner xsep=\footspace, inner ysep=0mm, font=\usebeamerfont{page number in head/foot}, color=fg] at ($(current page.south west) + (\Gm@lmargin,\footsize)$) {\usebeamertemplate{page number in head/foot}};
        \usebeamercolor{footline}
        \coordinate (footvbar south) at (\Gm@lmargin, 0);
        \coordinate (footvbar north) at (\Gm@lmargin, \footsize);
        \draw[color=fg] (footvbar south) -- (footvbar north);

        \iftubaf@beamer@framenofoottext\else
        \draw let \p{foottext west} = (footvbar south), \p{foottext east} = (current page.south east) in node [
            anchor=north west,
            align=flush left,
            font=\usebeamerfont{footline},
            text width = {\dimexpr \x{foottext east} - \x{foottext west} - 2\footspace \relax},
            inner xsep=\footspace,
            inner ysep=0mm,
            color=fg,
        ] at (footvbar north) {\usebeamertemplate{foottext}};
        \fi
    \end{tikzpicture}
    \let\speaker\tubaf@beamer@oldspeaker
}
[action]
{
    \setlength{\footsize}{#1}
    \setlength{\footspace}{1mm}
    \setlength{\foottrapezoidmargin}{2mm}
}

\defbeamertemplate{footline}{empty}{
    \begin{tikzpicture}[remember picture, overlay]
        \useasboundingbox (current page.south west) rectangle ($(current page.south east) + (0,5mm)$);
        \usebeamercolor{page number in head/foot}
        \node[anchor=south west, inner sep=\footspace, font=\usebeamerfont{page number in head/foot}, color=fg] at (current page.south west) {\usebeamertemplate{page number in head/foot}};
    \end{tikzpicture}
}
[action]
{
    \setlength{\footsize}{0mm}
    \setlength{\footspace}{1mm}
    \setlength{\foottrapezoidmargin}{4mm}
    \setbeamerfont{page number in head/foot}{size=\tiny}
    \setbeamercolor{page number in head/foot}{fg=darkgray}
}

\defbeamertemplatealias{footline}{default}{large}
\setbeamertemplate{footline}[default]

\setbeamertemplate{background}{
    \begin{tikzpicture}[remember picture, overlay]
        \usebeamercolor{background}
        \if@tubaf@beamer@foot@trapezoid
        \tubaftrapezoidbottom[fill=fg,opacity=\tubaf@beamer@foot@trapezoid@opacity]{\dimexpr\footsize+\foottrapezoidmargin\relax};
        \fi
    \end{tikzpicture}
}

\setbeamertemplate{closing background}{
    \draw[fill=bg] (current page.south west) rectangle(current page.north east);
    \ifx\inserttitlegraphic\empty\else
    \node[
        anchor=center,
        text opacity=\tubaf@beamer@title@graphic@opacity,
        fill=bg
    ] at (current page.center) {\resizebox{1.01\paperwidth}{!}{\inserttitlegraphic}};
    \fi
    \tubaftrapezoidbottom[fill=fg]{\closingfootsize}
}
\setbeamercolor{closing background}{parent=title background}

\setbeamertemplate{closing head}{
    \node[
        anchor=north west,
        align=left,
        color=fg,
        name=closing,
        inner xsep=\Gm@lmargin,
        text width={\dimexpr1\paperwidth-\Gm@lmargin-\Gm@lmargin\relax},
        font=\usebeamerfont{closing}
    ] at (closing head) {\tubaf@closing};
}
\setbeamercolor{closing head}{parent=title head}

\setbeamertemplate{closing foot}{
    \node[
        anchor=south west,
        align=left,
        color=fg,
        inner xsep=\Gm@lmargin,
        inner ysep=0.5cm,
        text width={\dimexpr1\paperwidth-\Gm@lmargin-\Gm@lmargin\relax},
        font=\usebeamerfont{contact}
    ] at (closing foot) {\tubaf@contact};
}
\setbeamercolor{closing foot}{parent=title foot}

\setbeamertemplate{closing page}{
    \begin{tikzpicture}[remember picture, overlay]
        \useasboundingbox (current page.south west) rectangle(current page.north east);

        \node[
            anchor=north west,
            inner sep=\logoheadmargin,
            text width={\dimexpr\paperwidth-2\logoheadmargin\relax},
            align=center,
            name=closing logos,
            execute at begin node = \setlength{\lineskip}{0.2\logoheadsize}
        ] at (current page.north west) {\usebeamertemplate{title logo primary} \hfill \usebeamertemplate{title logo secondary}};

        \coordinate(closing head) at (closing logos.south west);
        \usebeamertemplate*{closing head}
        \coordinate(closing foot) at ($(current page.south west) + (0, 1ex)$);
        \usebeamertemplate*{closing foot}

        \begin{scope}[on background layer]
            \usebeamertemplate*{closing background}
        \end{scope}
    \end{tikzpicture}
}
