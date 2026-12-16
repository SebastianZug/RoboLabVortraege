\NeedsTeXFormat{LaTeX2e}
\ProvidesClass{tubaf-exam}[2025-11-06 TUBAF class for writing an exam]

\DeclareKeys[tubaf-exam]{
    tableofpoints.if = tubaf@exam@tableofpoints,
    tableofpoints.usage = preamble,
    tableofpoints-cols.store = \tubaf@exam@tableofpoints@cols,
    tableofpoints-cols.usage = load,
    points.store = \tubaf@exam@pointsformat,
    points.usage = preamble,
    points-abbrev.if = tubaf@exam@points@abbrev,
    points-abbrev.usage = load,
    examinfo.if = tubaf@exam@examinfo,
    examinfo.usage = preamble,
    printanswers.if = tubaf@exam@printanswers,
    printanswers.usage = preamble,
}

\SetKeys[tubaf-exam]{
    tableofpoints,
    tableofpoints-cols=10,
    points=inline,
}

\DeclareUnknownKeyHandler[tubaf-exam]{\PassOptionsToClass{\CurrentOption}{tubaf-article}}

\ProcessKeyOptions[tubaf-exam]

\LoadClass[titlepage=true]{tubaf-article}
\RequirePackage{tubaf-marks}
\SetKeys[tubaf-marks]{footmark=subject-title}
\ofoot{\tubaf@exam@pagename\space\thepage/\pageref{LastPage}}
\SetKeys[tubaf-title]{trapezoid=true}

\RequirePackage{tabularray, enumitem, tcolorbox}
\UseTblrLibrary{booktabs}
\RequirePackage{lastpage}
\RequirePackage{xparse, xstring}
\RequirePackage{newfile}

%%% Captionnames Definitions
\providecaptionname{english}{\tubaf@exam@subject}{Exam}
\providecaptionname{ngerman}{\tubaf@exam@subject}{Klausur}
\subject{\tubaf@exam@subject}
\author{}

\providecaptionname{english}{\tubaf@exam@datename}{Date}
\providecaptionname{ngerman}{\tubaf@exam@datename}{Datum}

\providecaptionname{english}{\tubaf@exam@timename}{Time for Answering}
\providecaptionname{ngerman}{\tubaf@exam@timename}{Bearbeitungszeit}

\providecaptionname{english}{\tubaf@exam@aidname}{Permitted Aids}
\providecaptionname{ngerman}{\tubaf@exam@aidname}{Zugelassene Hilfsmittel}

\providecaptionname{english}{\tubaf@exam@pagecountname}{Question Page Count}
\providecaptionname{ngerman}{\tubaf@exam@pagecountname}{Gesamtseiten der Aufgaben}

\providecaptionname{english}{\tubaf@exam@matriculationnumbername}{Matriculation Number}
\providecaptionname{ngerman}{\tubaf@exam@matriculationnumbername}{Matrikelnummer}

\providecaptionname{english}{\tubaf@exam@coursename}{Course}
\providecaptionname{ngerman}{\tubaf@exam@coursename}{Studiengang}

\providecaptionname{english}{\tubaf@exam@questionname}{Question}
\providecaptionname{ngerman}{\tubaf@exam@questionname}{Aufgabe}

\iftubaf@exam@points@abbrev
\providecaptionname{english}{\tubaf@exam@pointsname@singular}{Pt.}
\providecaptionname{ngerman}{\tubaf@exam@pointsname@singular}{Pkt.}
\providecaptionname{english}{\tubaf@exam@pointsname@plural}{Pts.}
\providecaptionname{ngerman}{\tubaf@exam@pointsname@plural}{Pkte.}
\else
\providecaptionname{english}{\tubaf@exam@pointsname@singular}{Point}
\providecaptionname{ngerman}{\tubaf@exam@pointsname@singular}{Punkt}
\providecaptionname{english}{\tubaf@exam@pointsname@plural}{Points}
\providecaptionname{ngerman}{\tubaf@exam@pointsname@plural}{Punkte}
\fi

\newcommand{\tubaf@exam@pointsname}[1]{%
    \if\relax\detokenize{#1}\relax\else
    \ifnum#1=1 \tubaf@exam@pointsname@singular\else\tubaf@exam@pointsname@plural\fi
    \fi
}

\providecaptionname{english}{\tubaf@exam@pointsname@table}{Points}
\providecaptionname{ngerman}{\tubaf@exam@pointsname@table}{Punkte}

\providecaptionname{english}{\tubaf@exam@pointsachievedname}{Achieved Points}
\providecaptionname{ngerman}{\tubaf@exam@pointsachievedname}{Erreichte Punkte}

\providecaptionname{english}{\tubaf@exam@pointsachievedsumname}{Total Achieved Points}
\providecaptionname{ngerman}{\tubaf@exam@pointsachievedsumname}{Erreichte Gesamtpunkte}

\providecaptionname{english}{\tubaf@exam@gradename}{Grade}
\providecaptionname{ngerman}{\tubaf@exam@gradename}{Note}

\providecaptionname{english}{\tubaf@exam@pagename}{Page}
\providecaptionname{ngerman}{\tubaf@exam@pagename}{Seite}

\providecaptionname{english}{\tubaf@exam@answerboxname}{Answer}
\providecaptionname{ngerman}{\tubaf@exam@answerboxname}{Antwort}

%%% question logic

\ExplSyntaxOn

\xdef\tubaf@exam@auxfile{\jobname.exx}
\gdef\tubaf@exam@tableofpoints@content{\textbf{??}}
\InputIfFileExists{\tubaf@exam@auxfile}{}{}

\gdef\tubaf@exam@auxfile@open{
    \newoutputstream{examfile}
    \openoutputfile{\tubaf@exam@auxfile}{examfile}
    \addtostream{examfile}{\protect\cs_new:cn{tubaf@exam@tableofpoints@contenta:}{}}
}

\gdef\tubaf@exam@auxfile@close{
    \tubaf@exam@tableofpoints@writerow
    \tubaf@exam@tableofpoints@writesum
    \closeoutputstream{examfile}
}

\newcounter{tubaf@questioncounter}
\setcounter{tubaf@questioncounter}{0}

\newcounter{tubaf@subquestioncounter}
\setcounter{tubaf@subquestioncounter}{0}

\newcounter{tubaf@totalpointscounter}
\setcounter{tubaf@totalpointscounter}{0}

\seq_new:N\tubaf_exam_questions_seq
\seq_new:N\tubaf_exam_question_points_seq

\int_new:N\tubaf_exam_questions_per_row_int
\int_set:Nn\tubaf_exam_questions_per_row_int{\tubaf@exam@tableofpoints@cols}
\int_new:N\tubaf_exam_questions_in_row_int
\int_new:N\tubaf_exam_table_count_int

% write table row to exx and reset lists
\newcommand\tubaf@exam@tableofpoints@writerow{
    \int_gincr:N\tubaf_exam_table_count_int
    \addtostream{examfile}{%
        \protect\cs_new:cn{tubaf@exam@tableofpoints@content\int_to_alph:n{\tubaf_exam_table_count_int + 1}:}{
            \protect\use:c{tubaf@exam@tableofpoints@content\int_to_alph:n{\tubaf_exam_table_count_int}:}
            \protect\vspace{-1.2pt}
            \begin{tblr}{
                    % colspec={l\prg_replicate:nn{\seq_count:N\tubaf_exam_questions_seq}{X[r]}}
                    colspec={l\prg_replicate:nn{\tubaf_exam_questions_per_row_int}{X[r]}}
                }
                \protect\toprule[1.5pt]
                \protect\tubaf@exam@questionname & \seq_use:Nn\tubaf_exam_questions_seq{ & }\prg_replicate:nn{\tubaf_exam_questions_per_row_int - \seq_count:N\tubaf_exam_questions_seq}{&} \\
                \protect\midrule
                \protect\tubaf@exam@pointsname@table & \seq_use:Nn\tubaf_exam_question_points_seq{ & } \\
                \protect\tubaf@exam@pointsachievedname \prg_replicate:nn{\seq_count:N\tubaf_exam_questions_seq}{ &}\\
                \protect\bottomrule[1.5pt]
            \end{tblr}
            \par
        }
    }
    \seq_gclear:N\tubaf_exam_questions_seq
    \seq_gclear:N\tubaf_exam_question_points_seq
    \int_gzero:N\tubaf_exam_questions_in_row_int
}

% add question to list and step counters
\newcommand\tubaf@exam@question@add[1]{
    \refstepcounter{tubaf@questioncounter}
    \int_compare:nNnTF{\tubaf_exam_questions_in_row_int}<{\tubaf_exam_questions_per_row_int}{}{\tubaf@exam@tableofpoints@writerow}
    \int_gincr:N\tubaf_exam_questions_in_row_int
    \seq_gput_right:Ne\tubaf_exam_questions_seq{\arabic{tubaf@questioncounter}}
    \seq_gput_right:Nn\tubaf_exam_question_points_seq{#1}
    \addtocounter{tubaf@totalpointscounter}{#1}
}

\newcommand\tubaf@exam@tableofpoints@writesum{
    \int_gincr:N\tubaf_exam_table_count_int
    \addtostream{examfile}{%
        \protect\cs_new:cn{tubaf@exam@tableofpoints@content\int_to_alph:n{\tubaf_exam_table_count_int + 1}:}{
            \protect\use:c{tubaf@exam@tableofpoints@content\int_to_alph:n{\tubaf_exam_table_count_int}:}
            \protect\vspace{1em}
            \protect
            \begin{tblr}{
                    colspec={l X[r,1] l X[l,2]}, hline{2} = {2,4}{solid}
                }
                \protect\tubaf@exam@pointsachievedsumname \protect\c_colon_str & /\ \arabic{tubaf@totalpointscounter} & \protect\tubaf@exam@gradename \protect\c_colon_str & \\
                \protect
            \end{tblr}
            \par
        }
    }
    \addtostream{examfile}{%
        \protect\gdef\protect\tubaf@exam@tableofpoints@content{\protect\use:c{tubaf@exam@tableofpoints@content\int_to_alph:n{\tubaf_exam_table_count_int + 1}:}}
    }
}

\ExplSyntaxOff

\newlength{\tubaf@questionvspace}
\newlength{\tubaf@subquestionvspace}

%%% definition of new commands
\gdef\tubaf@exam@time{}
\newcommand{\timetoanswer}[1]{\gdef\tubaf@exam@time{#1}}
\gdef\tubaf@exam@aids{}
\newcommand{\permittedaids}[1]{\gdef\tubaf@exam@aids{#1}}

\renewcommand{\tubaf@title@titlepage@prehook}{%
    \let\tubaf@exam@date\@date
    \let\@author\empty
    \let\@date\empty
    \renewcommand{\tubaf@shorttitle}{\@title}
    \renewcommand{\tubaf@title@titlepage@posthook}{\let\@date\tubaf@exam@date}
}

\NewDocumentCommand{\grid}{O{} m}{%
    \def\width{#1}%
    \ifx\width\empty
    \edef\width{\linewidth}%
    \fi%
    \iftubaf@exam@printanswers
    % when printing answers do nothing (no box)
    \else
    \def\gridwidth{\dimeval{5mm * \fpeval{trunc(\width / 5mm, 0)}}}
    \def\gridheight{\dimeval{5mm * \fpeval{trunc(#2 / 5mm, 0)}}}
    \begin{tikzpicture}
        \path[use as bounding box] (0,0) rectangle (\gridwidth,\gridheight);
        \draw[step=5mm, gray!50] (0,0) grid (\gridwidth,\gridheight);
    \end{tikzpicture}%
    \fi
}

\NewDocumentCommand{\lines}{O{} m}{%
    \def\width{#1}%
    \ifx\width\empty
    \edef\width{\linewidth}%
    \fi%
    % \vspace{9mm}
    \iftubaf@exam@printanswers
    % when printing answers do nothing (no box)
    \else
    \begin{tikzpicture}[baseline=(current bounding box.north)]
        \ifnum#2>0
        \path[use as bounding box] (0,0) rectangle (\width,{(#2*9mm)});
        \else
        \path[use as bounding box] (0,0) rectangle (0pt,0pt);
        \fi
        \ifnum#2>0
        \foreach \i in {1,...,#2} {%
            \draw[gray!50] (0,{(\i*9mm)}) -- (\width,{(\i*9mm)});%
        }%
        \fi
    \end{tikzpicture}%
    \fi
}

\AtBeginDocument{%
    \tubaf@exam@auxfile@open
}

\AtEndDocument{%
    \tubaf@exam@auxfile@close
}

\newcommand{\tableofpoints}{%
    \tubaf@exam@tableofpoints@content
}

\newkomafont{pointsinmargin}{\tiny}

\newcommand\tubaf@exam@makequestionheader[4]{%
    \noindent\hangindent=\tubaf@exam@questionindent\hangafter=1\makebox[\tubaf@exam@questionindent][l]{\textbf{\arabic{#1}.}}%
    \Ifstr{#2}{none}{#3}{%
        \Ifstr{#2}{inline}{#3\ifnum#4>0 ~(\mbox{#4~\tubaf@exam@pointsname{#4}})\fi}{%
            \Ifstr{#2}{inmargin}{\ifnum#4>0\marginline{\usekomafont{pointsinmargin} #4~\tubaf@exam@pointsname{#4}}\fi#3}{%
                \ClassError{tubaf-exam}{invalid value given for option 'points', valid are 'none', 'inline', 'inmargin'}{}
            }%
        }%
    }%
}

\newlength{\tubaf@exam@questionindent}
\setlength{\tubaf@exam@questionindent}{2em}

\NewDocumentEnvironment{question}{O{10mm} m O{0}}{%
    \tubaf@exam@question@add{#3}
    \setcounter{tubaf@subquestioncounter}{0}%
    \iftubaf@exam@printanswers
    \setlength{\tubaf@questionvspace}{10mm}%
    \else
    \setlength{\tubaf@questionvspace}{#1}%
    \fi
    \tubaf@exam@makequestionheader{tubaf@questioncounter}{\tubaf@exam@pointsformat}{#2}{#3}
    \nopagebreak\par\vspace{0.25em}
    \addmargin[\tubaf@exam@questionindent]{0pt}%
}{%
    \endaddmargin%
    \par\vspace{\tubaf@questionvspace}%
}

\NewDocumentEnvironment{subquestion}{O{10mm} m O{0}}{%
    \stepcounter{tubaf@subquestioncounter}%
    \iftubaf@exam@printanswers
    \setlength{\tubaf@subquestionvspace}{5mm}%
    \else
    \setlength{\tubaf@subquestionvspace}{#1}%
    \fi
    \tubaf@exam@makequestionheader{tubaf@subquestioncounter}{\tubaf@exam@pointsformat}{#2}{#3}
    \nopagebreak\par\vspace{0.25em}
    \addmargin[\tubaf@exam@questionindent]{0pt}%
}{%
    \endaddmargin%
    \par\vspace{\tubaf@subquestionvspace}%
}

\let\tubaf@oldcheck\check
% new environments for reuse inside question environments
\NewDocumentEnvironment{multiplechoice}{O{2em}}{%
    % optional left margin
    \renewcommand{\check}{\iftubaf@exam@printanswers
    \item[\rule{2.5mm}{2.5mm}]\else
\item\fi}
    \itemize[label=\boxframe{2.5mm}{2.5mm}{0mm}, leftmargin=#1]%
}{%
    \enditemize%
}

\NewDocumentEnvironment{singlechoice}{O{2em}}{%
    \renewcommand{\check}{\iftubaf@exam@printanswers
    \item[\raisebox{1pt}{\tikz\fill (0,0) circle (0.3em);}]
        \else
\item\fi}
    \itemize[label=\raisebox{1pt}{\tikz\draw (0,0) circle (0.3em);}, leftmargin=#1]%
}{%
    \enditemize%
}

\iftubaf@exam@printanswers
\NewDocumentEnvironment{answer}{m}{%
    \begin{tcolorbox}[colframe=tubaf-primary!75, colback=white]%
        {\large \bfseries \color{tubaf-primary-dark} \tubaf@exam@answerboxname} \\
        #1
    \end{tcolorbox}%
}{}
\NewDocumentCommand{\blank}{m}{%
    \tcbox[nobeforeafter,tcbox raise base,height=1.8em,valign=center,colframe=tubaf-primary!75,colback=white,left=3mm,right=3mm,top=0pt,bottom=0pt]{\color{tubaf-primary-dark}#1}%
}
\else
\NewDocumentEnvironment{answer}{m}{}{ }
\NewDocumentCommand{\blank}{m}{
    \tcbox[nobeforeafter,tcbox raise base,height=1.8em,valign=center,colframe=tubaf-primary!75,colback=white,left=3mm,right=3mm,top=0pt,bottom=0pt]{\color{white} #1}%
}%
\fi

%%% definition of titlepage
\titlefoot{
    \iftubaf@exam@tableofpoints\tableofpoints
    \vspace{10mm}
    \fi

    \let\and\\
    \edef\tubaf@exam@foot@tablecontent{
        \ifx\tubaf@exam@time\empty\else
        \tubaf@exam@timename: & \tubaf@exam@time \\
        \fi
        \ifx\tubaf@exam@aids\empty\else
        \noexpand\tubaf@exam@aidname: & \tubaf@exam@aids \\
        \fi
    }
    \begin{tblr}[expand=\tubaf@exam@foot@tablecontent]{ll}
        \tubaf@exam@datename:      & \tubaf@exam@date \\
        \tubaf@exam@foot@tablecontent
        \tubaf@exam@pagecountname: & \pageref{LastPage} \\[3em]
    \end{tblr}

    \iftubaf@exam@examinfo
    \begin{tblr}{colspec={l X[l,1] l X[l,2]}, hline{2} = {2,4}{solid}}
        \tubaf@exam@matriculationnumbername: & &
        \tubaf@exam@coursename:              &
    \end{tblr}
    \fi
}
